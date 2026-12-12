//! `robotd` — the robot control daemon.
//!
//! The 50 Hz control loop, the `robot.*` socket, and the health the updater gates on
//! (`docs/design/robotd-design.md` §1.4, §3.4).
//!
//! **Health is why the daemon has the shape it does.** The updater's auto-rollback is only
//! meaningful if `robot.health` means something, and it used to mean "the loop ticked once" —
//! so every rollback was tested against a placeholder. It now means **the loop is meeting its
//! deadline**: a loop running at 60% of target is alive, answers every request, and is badly
//! broken.
//!
//! Holding the pose with no policy (`policy.enabled = false`) stays the right thing to be doing
//! while someone deliberately breaks releases at a bench: the bus sees the real load at the
//! real rate, and nothing falls over when a bad build lands.
//!
//! Every method must be answerable *while the robot is in a bad state*,
//! since that is exactly when it is asked. So the IPC side reads atomics the control loop
//! publishes and never calls into the loop — a wedged loop reports itself unhealthy rather
//! than hanging the caller.

mod audio_job;
mod chorale;
mod control;
mod ground_recovery;
mod intents;
mod params;
mod park;
mod servo_maintenance;
mod soc;
mod sound;
mod theremin;
mod trial_safety;

use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use arc_swap::{ArcSwap, ArcSwapOption};
use clap::{Parser, Subcommand};
use duck_control::bus_feetech::FeetechConfig;
use duck_control::bus_select::BusProtocol;
use duck_control::fall::{FallPredictor, FallPredictorConfig};
use duck_control::io::RobotIo;
use duck_control::obs::{BodyPose, Command as PolicyCommand};
use duck_control::policy::{DEFAULT_STANDING_THRESHOLD, Policy, PolicyError, PolicyPaths};
use duck_control::safety::{Safety, SafetyConfig};
use duck_control::{DEFAULT_POSITION, FakeIo, NUM_JOINTS};
use duck_ipc_proto as proto;
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::net::{UnixListener, UnixStream};

use control::{Controller, Driving, SkillTuning, Tuning};
use intents::Intents;
use params::{Mode, Params, Slot};
use trial_safety::{FeedbackStep, WalkFeedback};

/// What to do when the shutdown sequence completes. Injected so the tests can observe the
/// call instead of powering off the machine running them.
type PowerOff = Arc<dyn Fn() + Send + Sync>;

/// Model API version this build implements (`updater-design.md` §5.5). Bump when the
/// sensor-input / actuator-output contract a model sees changes.
// API 2 adds explicit recurrent state; API 1 feed-forward models remain supported.
const MODEL_API: u32 = 2;

/// Socket mode. Same reasoning as `updaterd`'s: the group decides who may ask.
const SOCKET_MODE: u32 = 0o660;

const MAX_LINE: usize = 64 * 1024;

/// How often the loop logs a summary at `info`.
///
/// Per-tick logging would be ~4.3M lines a day at 50 Hz. That is not merely noise: under a
/// journal size cap it is what *evicts* the logs support needs.
const LOOP_SUMMARY_INTERVAL: Duration = Duration::from_secs(300);

/// How often an *isolated* dropped bus transaction is worth a line.
///
/// One drop is ordinary on a serial bus and a run of them is a fault, so the loop logs the first
/// of a run and every tenth after it. That rule reads `consecutive_errors`, which resets on the
/// next good read — so it never fired on the case a board actually produces: one drop, one good
/// read, one drop, at about a hertz, forever `consecutive=1`. Every one of them was logged.
///
/// Which is the failure [`LOOP_SUMMARY_INTERVAL`] exists to prevent, arriving by another door: a
/// journal under a size cap, filled with the most ordinary event the robot has, evicting the
/// history somebody will need — and, since `duckctl logs` reads that journal over a radio, forty
/// lines of it saying nothing else.
///
/// So an isolated drop gets one line a minute, carrying how many it stands for. A *run* is not
/// rate-limited: that is the spasm, and it stays as loud as it was.
const BUS_DROP_QUIET: Duration = Duration::from_secs(60);

/// How fast the beak follows the vowel being sung, as a time constant.
///
/// A vowel is a step — `ah` opens the mouth to 0.90 and `mm` to 0.02 — and a servo asked to jump
/// between them on a 20 ms tick twitches rather than sings. This is roughly how fast a jaw moves.
const CHORALE_MOUTH_TAU_S: f64 = 0.09;

/// How far a subscriber may fall behind before it starts losing frames.
///
/// Five seconds at 50 Hz. State is advisory: a client that cannot keep up gets a gap, never
/// backpressure onto the control loop. Same rule the updater applies to progress.
const STATE_BUFFER: usize = 256;

/// Window over which the achieved rate is measured, and therefore how quickly a degraded
/// loop becomes visible to the health gate. Doubles as the slow-sensor sampling interval
/// ([`publish_slow_sensors`]).
const RATE_WINDOW: Duration = Duration::from_secs(1);

/// How long the ramp to the home pose takes when the policy is first enabled.
///
/// The same two seconds `robotd init` uses, and for the same reason: fast enough that nobody wonders
/// whether the button did anything, slow enough that a robot going from limp to standing does not
/// snap. Not a parameter yet — one number with no evidence that anyone wants a different one.
const HOME_RAMP: Duration = Duration::from_secs(2);

/// Smoothing on the reported battery voltage. At one sample per [`RATE_WINDOW`] this is a
/// ~10 s time constant, which is what makes the number readable: the raw voltage sags
/// several tenths of a volt on every step and recovers between them, so an unsmoothed
/// reading swings while the pack is doing nothing unusual. Borrowed, with the figure, from
/// `microduck_runtime`.
const BATTERY_EMA_ALPHA: f64 = 0.1;

/// How long the shutdown sit gets before torque is cut and the machine powers off, when no
/// controller is there to say. The sitstand descent is a deliberate ~2 s glide; the prototype
/// gives it four seconds, and a running controller derives the same from the set's `ramp_s`
/// (`Controller::shutdown_sit_secs`).
const SHUTDOWN_SIT: Duration = Duration::from_secs(4);

/// How many consecutive failed bus reads the policy may drive through on the last good
/// sample before it stops.
///
/// **One dropped Dynamixel transaction is ordinary** — `robotd` says so itself when it logs
/// one — and it must therefore be *invisible*. It was not: a failed read used to stop the
/// policy for that tick, which commanded the hold pose and reset the controller, so every
/// ordinary dropped read produced a visible twitch. Measured on a bench robot at ~8 drops a
/// minute with a monitor attached, which is exactly the reported "random tiny spasms".
///
/// Coasting is safe because the observation is *already* a tick old by construction: at
/// 50 Hz the policy is trained on data of exactly this age, and a second tick of it is
/// inside that. Three ticks (60 ms) covers a drop, a retry and a slow tick; past that the
/// robot genuinely cannot see, and holding still is the honest answer.
const COAST_TICKS: u32 = 3;

/// How long driving must have been interrupted before the controller is reset.
///
/// The reset zeroes the action history the policy observes and drops the low-pass anchor,
/// which is right after a real pause and is itself a discontinuity after a 20 ms hiccup —
/// the very jolt it exists to prevent.
const RESET_AFTER_PAUSE: Duration = Duration::from_millis(200);

/// Mean leg-joint deviation from the home pose above which a boot counts as seated —
/// hips and knees folded far from standing. The prototype's threshold.
const SEATED_BOOT_RAD: f64 = 0.30;

/// Where the limp-fall sequence is (`[safety] limp_fall`).
///
/// The daemon's only answer to a fall, and it runs *during* one rather than after it: the
/// trigger is [`duck_control::fall::FallPredictor`], not the `fallen` verdict, because a
/// verdict that waits for the robot to be down cannot make it soft before it lands.
///
/// The verdict is still tracked and published throughout — it just does not gate anything.
#[derive(Debug, Clone, Copy, PartialEq)]
enum LimpFall {
    Idle,
    /// Gains at `gain_limp`, joints commanded to wherever they already are — the softest
    /// thing the servos can do short of cutting torque, which would drop the head on the
    /// floor and lose the pose the next phase ramps from.
    Limp {
        since: Instant,
        landing: Landing,
    },
    /// Ramping from where the robot landed back to the standing pose, so the standing
    /// policy starts from the still, known posture it stands up from cleanly.
    Posing {
        from: [f64; NUM_JOINTS],
        since: Instant,
    },
}

/// Watching a limping robot for the moment it stops moving.
///
/// The end of the limp is read from the gyro rather than timed, because the falls are not
/// all the same length: a stumble is over in a few hundred milliseconds and a topple off a
/// table takes most of a second, and ending the limp early is landing stiff after all.
/// Debounced, because a tumbling robot passes through instants of near-zero rate on its
/// way over — one quiet sample is not a landing.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct Landing {
    still_for: Duration,
}

impl Landing {
    /// One tick. `rate` is the gyro magnitude in rad/s, or `None` for a tick with no fresh
    /// sample — which resets rather than accumulates: a robot nobody can read is not a
    /// robot anybody has seen go still.
    fn observe(&mut self, rate: Option<f64>, period: Duration, below: f64, held: Duration) -> bool {
        self.still_for = match rate {
            Some(rate) if rate < below => self.still_for.saturating_add(period),
            _ => Duration::ZERO,
        };
        self.still_for >= held
    }
}

impl LimpFall {
    /// The interpolated pose target for this tick, or `None` once the ramp is done.
    ///
    /// The same linear shape as [`Bringup::homing_target`], and separate from it on
    /// purpose: that ramp is bring-up from limp at the policy gain over a fixed two
    /// seconds, this one is a landed robot being put back into shape, and both its
    /// duration and its gain are tunable because both depend on how the robot lands.
    fn pose_target(&self, now: Instant, over: Duration) -> Option<[f64; NUM_JOINTS]> {
        let LimpFall::Posing { from, since } = self else {
            return None;
        };
        let t = now.duration_since(*since).as_secs_f64() / over.as_secs_f64();
        if t >= 1.0 {
            return None;
        }
        let mut target = [0.0; NUM_JOINTS];
        for (i, slot) in target.iter_mut().enumerate() {
            *slot = from[i] + (DEFAULT_POSITION[i] - from[i]) * t;
        }
        Some(target)
    }
}

#[derive(Parser, Debug)]
#[command(name = "robotd", about = "Robot control daemon", version)]
struct Args {
    /// Socket to serve the `robot.*` API on. `updaterd --robot-socket` must match.
    #[arg(long, default_value = "/run/robotd.sock")]
    socket: PathBuf,

    /// Params file. Defaults to `/etc/robot/robotd.toml`, which may be absent — an
    /// unprovisioned board comes up on defaults. A path given here must exist.
    #[arg(long)]
    params: Option<PathBuf>,

    /// Serial port override, for a board wired differently from the shipped default.
    #[arg(long)]
    port: Option<String>,

    /// Run against a robot made of nothing. For laptop development and tests, and for the cases
    /// `--sim` does not cover: no physics, no falling over, positions that echo back perfectly.
    #[arg(long)]
    fake: bool,

    /// Run against a robot in MuJoCo, at `host:port`.
    ///
    /// **The same daemon, a simulated body.** Everything above `duck_control::io::RobotIo` — the
    /// loop, the policy, safety, fall detection, odometry, kinematics, every IPC call — is the code
    /// that runs on a robot, unchanged and unable to tell. `duck_control::sim` has the protocol and
    /// the reasons for its shape; `docs/design/simulation.md` has what it is and is not a twin of.
    ///
    /// Nothing is connected until the first tick, and a simulator that goes away is retried on
    /// every tick after — restarting MuJoCo must not mean restarting the duck.
    #[arg(long, conflicts_with = "fake")]
    sim: Option<String>,

    /// Do not load a policy: run the loop and hold the startup pose.
    ///
    /// Distinct from a policy that failed to load, which is unhealthy. This is the
    /// configuration to use when the thing under test is the updater rather than the gait —
    /// nothing falls over when a deliberately broken release lands.
    #[arg(long)]
    no_policy: bool,

    /// Report unhealthy. For exercising the updater's rollback path on a bench robot
    /// without having to break a real build.
    #[arg(long)]
    unhealthy: bool,

    /// Report that it is not safe to restart, as if the robot were moving.
    #[arg(long)]
    busy: bool,

    #[command(subcommand)]
    command: Option<Command>,
}

#[derive(Subcommand, Debug)]
enum Command {
    /// Enable torque and move to the home pose, then exit.
    ///
    /// Explicit, and separate from running the daemon, because the control loop must never
    /// move the robot on its own: `robotd` restarting during an update would otherwise make
    /// a standing robot lurch, which is both a fall risk and a confounder when the thing
    /// under test is the updater.
    Init {
        #[arg(long, default_value = "2s", value_parser = parse_duration)]
        duration: Duration,
    },
}

fn parse_duration(raw: &str) -> Result<Duration, String> {
    let (value, scale) = match raw.strip_suffix("ms") {
        Some(v) => (v, 1u64),
        None => match raw.strip_suffix('s') {
            Some(v) => (v, 1000),
            None => (raw, 1000),
        },
    };
    value
        .parse::<u64>()
        .map(|n| Duration::from_millis(n * scale))
        .map_err(|_| format!("expected e.g. 500ms or 2s, got {raw:?}"))
}

/// What the control loop publishes about itself.
///
/// Atomics rather than a mutex on purpose: the IPC side must never be able to block on the
/// control loop. A robot whose loop is wedged still has to be able to say "I am not
/// healthy" — if answering required the loop's lock, the one situation where `updaterd`
/// needs an answer is the situation it would hang in.
/// [`Mode`] as the byte [`RobotState::mode`] holds, and back.
///
/// Two tiny functions rather than a numeric cast, so the mapping is written down once: a mode
/// added later gets a code here and nowhere else, and an unknown byte reads as walking rather
/// than panicking on the IPC thread.
fn mode_code(mode: Mode) -> u8 {
    match mode {
        Mode::Walk => 0,
        Mode::Roller => 1,
    }
}

fn mode_of(code: u8) -> Mode {
    match code {
        1 => Mode::Roller,
        _ => Mode::Walk,
    }
}

/// The policy file names for one mode, as a set.
///
/// `None` in a skill slot doubles as "this robot cannot do that", which is what lets `dispatch`
/// refuse a `robot.do` for a skill this mode has no network for instead of queueing a request the
/// loop will drop — and roller mode is exactly that case: no standing network, a crouch where the
/// ground pick was.
#[derive(Debug, Clone, Default)]
struct PolicyNames {
    walk: Option<String>,
    stand: Option<String>,
    sitstand: Option<String>,
    ground_pick: Option<String>,
    /// The configurable one-shots this robot has, in priority order — the names a client may
    /// ask for, and the answer to "what can this robot do".
    skills: Vec<String>,
}

impl PolicyNames {
    /// The names for `policy`, or all-`None` when no policy is wanted.
    fn of(policy: &params::ResolvedPolicy) -> Self {
        if !policy.enabled {
            return Self::default();
        }
        let name = |path: &Option<std::path::PathBuf>| path.as_deref().and_then(file_name);
        Self {
            walk: file_name(&policy.walk),
            stand: name(&policy.stand),
            sitstand: name(&policy.sitstand),
            ground_pick: name(&policy.ground_pick),
            skills: policy.skills.iter().map(|s| s.name.clone()).collect(),
        }
    }
}

/// Why a slot is not running what was asked of it, for as long as that stays true.
///
/// A `Vec` rather than seven fields or a map: it is empty on nearly every robot, at most seven
/// long, and the linear scan is over a list shorter than the branch predictor's memory.
#[derive(Debug, Default, Clone)]
struct SlotErrors(Vec<(Slot, String)>);

impl SlotErrors {
    fn get(&self, slot: Slot) -> Option<&str> {
        self.0
            .iter()
            .find(|(s, _)| *s == slot)
            .map(|(_, reason)| reason.as_str())
    }

    fn set(&mut self, slot: Slot, reason: String) {
        self.clear(slot);
        self.0.push((slot, reason));
    }

    fn clear(&mut self, slot: Slot) {
        self.0.retain(|(s, _)| *s != slot);
    }
}

/// Where a policy file came from, for `robot.policies`.
///
/// Three origins, and the path is enough to tell them apart because the path is *made* of the
/// answer: the official set lives in its own directory, and a fetched policy lands under
/// `<library>/<org>/<name>/<revision>/`, so the org that published it is a path component. A
/// file anywhere else is one somebody put there by hand.
///
/// **Not a security boundary**, and nothing here pretends otherwise. Someone who can edit
/// `robotd.toml` can point a slot at a directory named to look official, and someone who can do
/// that can run whatever they like anyway. What stands between a bad policy and a broken robot
/// is the safety layer and the shape gate, not this label
/// (`docs/design/policy-channel-design.md` §2). This is here so a person can see what they are
/// running.
fn origin_of(path: &std::path::Path) -> &'static str {
    if path.starts_with(params::POLICY_DIR) {
        return "official";
    }
    if let Ok(rest) = path.strip_prefix(params::POLICY_LIBRARY)
        && let Some(org) = rest.components().next()
    {
        return if org.as_os_str() == OFFICIAL_ORG {
            "official"
        } else {
            "community"
        };
    }
    "local"
}

/// The org whose policies are official. One constant, matching `updater::policy::OFFICIAL_ORG`:
/// a robot that can be *told* which org to trust has a badge that means nothing.
const OFFICIAL_ORG: &str = "pollen-robotics";

/// The per-slot answer to `robot.policies`: what is loaded, from where, and why not.
///
/// Derived rather than stored, from the three things that between them decide it — what config
/// says, what that resolved to, and what failed. Storing it instead would be a fourth place for
/// the same fact, updated from three.
fn slot_report(
    policy_params: &params::PolicyParams,
    cfg: &params::ResolvedPolicy,
    errors: &SlotErrors,
) -> Vec<proto::PolicySlot> {
    Slot::ALL
        .into_iter()
        .map(|slot| {
            let path = cfg.slot(slot);
            proto::PolicySlot {
                slot: slot.as_str().to_owned(),
                path: path.map(|p| p.display().to_string()),
                origin: path.map(|p| origin_of(p).to_owned()),
                overridden: policy_params.slot(slot).is_some(),
                error: errors.get(slot).map(str::to_owned),
            }
        })
        .collect()
}

/// Drop any *overridden* slot whose file will not load, before the controller is built.
///
/// The sharp edge of `robotctl policy load` writing config: a file that loaded when it was tried
/// can be gone by the next boot — deleted, on a wiped library, on a reflashed board whose config
/// was restored. Without this the daemon reports unhealthy on every start, and `updaterd`'s
/// health gate then rolls back daemon releases for a reason no release caused: an update loop
/// over a missing file no update could have supplied.
///
/// So an override that will not load costs its slot and nothing else. The slot falls back to the
/// mode's default, the reason is recorded, and health reports **degraded** — the state for a
/// fault that belongs to the board rather than to the release being gated, where reverting the
/// daemon cannot help and only churns the boot counter.
///
/// **Only overrides.** An official path that will not load is a broken bundle and must reach the
/// health gate as unhealthy, which is exactly what rolls it back.
///
/// **And only faults that name a file.** A missing ONNX Runtime fails every path equally; taking
/// it as evidence against each override in turn would silently strip a board's whole
/// configuration because a dylib was not installed. `docs/design/policy-channel-design.md` §5.
fn drop_unloadable_overrides(policy_params: &mut params::PolicyParams, errors: &mut SlotErrors) {
    drop_unloadable_overrides_with(policy_params, errors, duck_control::policy::validate)
}

/// [`drop_unloadable_overrides`] with the check injected, so its two rules can be tested on a
/// machine that has no ONNX Runtime — which is every machine this repository's tests run on, and
/// is itself one of the cases the rules are about.
fn drop_unloadable_overrides_with(
    policy_params: &mut params::PolicyParams,
    errors: &mut SlotErrors,
    validate: impl Fn(&std::path::Path) -> Result<(), PolicyError>,
) {
    if !policy_params.enabled {
        return;
    }
    // A `walk = "none"` already in the file, from a `policy load walk none` this daemon used to
    // accept. `resolved` now falls back rather than panicking, so the robot walks — but it walks
    // with something the config does not name, which is exactly what this reports.
    if policy_params
        .slot(Slot::Walk)
        .as_deref()
        .is_some_and(params::is_none_sentinel)
    {
        tracing::error!("[policy] walk = \"none\" cannot be honoured; using this robot's own");
        errors.set(
            Slot::Walk,
            "the walking policy cannot be switched off; using this robot's own".to_owned(),
        );
        policy_params.set_slot(Slot::Walk, None);
    }

    for slot in Slot::ALL {
        if policy_params.slot(slot).is_none() {
            continue;
        }
        let cfg = policy_params.resolved();
        // A slot set to the literal "none" resolves to nothing, and disabling a capability on
        // purpose is not a fault to fall back from.
        let Some(path) = cfg.slot(slot) else {
            continue;
        };
        let Err(e) = validate(path) else {
            continue;
        };
        if e.path().is_none() {
            tracing::error!(error = %e, "cannot validate policies at all; leaving config alone");
            return;
        }
        tracing::error!(
            slot = slot.as_str(),
            path = %path.display(),
            error = %e,
            "override will not load; falling back to this slot's default"
        );
        errors.set(slot, e.to_string());
        policy_params.set_slot(slot, None);
    }
}

const SERVO_SESSION_TTL: Duration = Duration::from_secs(4);

#[derive(Debug)]
struct ServoLease {
    id: String,
    peer: String,
    last_seen: Instant,
}

#[derive(Debug, Default)]
struct DriverLease {
    owner: Option<String>,
    /// A released/taken-over peer cannot issue delayed notifications on its old connection.
    revoked: HashSet<String>,
}

/// A maintenance lease cannot outlive the IPC connection that owns it. The finite TTL remains a
/// fallback for a wedged task/process, while ordinary EOF/write errors return control immediately.
struct ServoConnectionGuard {
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    peer: String,
}

impl Drop for ServoConnectionGuard {
    fn drop(&mut self) {
        if let Ok(mut lease) = self.state.servo_session.lock()
            && lease
                .as_ref()
                .is_some_and(|active| active.peer == self.peer)
        {
            *lease = None;
            self.state
                .servo_session_active
                .store(false, Ordering::Release);
            if self
                .state
                .servo_maintenance_torque_off
                .swap(false, Ordering::AcqRel)
            {
                self.intents.request_relax();
            }
        }
        if let Ok(mut lease) = self.state.driver_session.lock() {
            lease.revoked.remove(&self.peer);
            // A peer that was taken over is no longer allowed to mutate shared intents as its
            // old socket closes. Only the current owner may install the disconnect barrier.
            if lease.owner.as_deref() == Some(&self.peer) {
                lease.owner = None;
                self.state
                    .recovery
                    .lock()
                    .unwrap()
                    .fail("driving connection disconnected");
                self.intents.stop();
                // Trial disable holds the measured pose; unlike native mode it does not
                // request HOME. Losing a controller must not keep an unobserved gait running.
                if self.state.trial_profile {
                    self.intents.set_enabled(false);
                }
                self.intents.clear_driver_pose();
            }
        }
    }
}

struct RobotState {
    /// Epoch for every timestamp below. `Instant` so the clock cannot go backwards.
    started: Instant,
    ticks: AtomicU64,
    /// Ticks whose work overran the period. Cumulative, for diagnosis; the rate check is
    /// what catches a sustained problem.
    missed: AtomicU64,
    /// Microseconds since `started` at the last completed tick.
    last_tick_us: AtomicU64,
    /// Timestamp (+1) of the last successful servo sample; zero means never sampled.
    last_servo_sample_us: AtomicU64,
    /// Achieved rate over the last window, as `f64::to_bits`. Zero until the first window
    /// closes, which is why the stall check carries the first second.
    achieved_hz: AtomicU64,
    /// Consecutive failed bus reads. Reset by any success.
    consecutive_errors: AtomicU32,
    /// Failed attempts to bring the bus up — opening it, verifying its registers, or
    /// reading the startup pose. Non-zero means the loop is still waiting for a robot to
    /// answer and has never commanded anything.
    startup_bus_failures: AtomicU32,
    /// Motor-bus voltage, EMA-smoothed, as `f64::to_bits`. Zero means *not read yet* — a
    /// distinction that has to survive to the wire, since zero volts and unknown volts look
    /// nothing alike to whoever is deciding whether to charge the robot.
    battery_v: AtomicU64,
    execution: ArcSwapOption<proto::ExecutionHealth>,
    recovery: Mutex<ground_recovery::Recovery>,
    walk_trace: Mutex<trial_safety::WalkTrace>,
    battery_raw_v: AtomicU64,
    battery_sample_us: AtomicU64,
    /// Hottest servo of the last thermal sample: temperature as `f64::to_bits`, and which
    /// joint it was. Zero means *not read yet*, same as the battery.
    motor_max_c: AtomicU64,
    motor_mean_c: AtomicU64,
    /// Index into [`duck_control::JOINT_NAMES`] of the hottest joint.
    motor_hottest: AtomicU32,
    /// Hottest board thermal zone, as `f64::to_bits`. Zero means no reading — off Linux, or a
    /// kernel with no thermal sysfs ([`soc`]).
    cpu_temp_c: AtomicU64,
    /// Mirrors of the bus's own IMU diagnostics, refreshed with the thermal sample. Held here
    /// so the IPC side can report them without touching the loop's IO.
    imu_stale_blocks: AtomicU64,
    /// Stale reads in a row as of the last sample. Sampled rather than watched, which is fine
    /// for the fault it describes: a board that has stopped refreshing keeps repeating, so its
    /// run is still growing whenever the next sample lands.
    imu_stale_run: AtomicU64,
    imu_ready: AtomicBool,
    shutdown: AtomicBool,
    /// Bounded request hand-off; only the control thread consumes bus operations.
    servo_maintenance: servo_maintenance::ServoMaintenanceQueue,
    /// Active lease suppresses normal control writes until the owner explicitly ends it.
    servo_session: Mutex<Option<ServoLease>>,
    /// Cross-client movement lease. Unlike websocket-local ownership this also covers `padd`.
    driver_session: Mutex<DriverLease>,
    servo_session_active: AtomicBool,
    /// Last explicit torque command in the active Studio lease. An explicit OFF must survive
    /// handoff: restore robotd's native RAM snapshot and enter Limp before normal targets resume.
    servo_maintenance_torque_off: AtomicBool,
    /// A completed explicit relax; invalidated before initialization, driving or maintenance.
    protocol_restart_relaxed: AtomicBool,
    /// Active servo protocol, for the typed Studio-session capability response.
    servo_bus_protocol: String,
    /// Fan-out for `robot.state`. Bounded and lossy by design — see [`STATE_BUFFER`].
    state_tx: tokio::sync::broadcast::Sender<proto::RobotState>,
    /// What `btd` should be advertising, published when it changes.
    ///
    /// A broadcast channel like the state stream, and for the same reason: `btd` subscribes, and a
    /// `robotd` with nobody subscribed must not be blocked by that. Small buffer — a subscriber
    /// that has fallen behind on beacons wants the newest one, not a backlog of beats that have
    /// already passed.
    chorale_tx: tokio::sync::broadcast::Sender<proto::ChoraleAdvertise>,
    /// Why the policy is not loaded, if it is not. Set once at startup; the loop keeps
    /// running and holds the pose, so a broken bundle is a rollback rather than a crash.
    policy_error: ArcSwapOption<String>,
    /// Why the last policy change failed, when it named no slot to blame it on.
    ///
    /// **Not [`RobotState::policy_error`]**, and the difference is the health verdict.
    /// That one is the release's own policy failing to load, which is unhealthy and rolls the
    /// release back. This is somebody's *change* failing — a reload after a skill was added, a
    /// whole-robot reset — where the robot is still running the policy it had, so it is degraded
    /// and a rollback would fix nothing.
    ///
    /// A change to one slot is reported on that slot instead, which says more.
    policy_change_error: ArcSwapOption<String>,
    /// Which policy files this process is running, as file names. `None` when the policy is
    /// disabled.
    ///
    /// From the params rather than from the loaded network, and therefore known before the
    /// control thread has finished loading anything — a client that subscribes during startup
    /// gets the answer rather than a race. What *failed* to load is `policy_error`; this is
    /// what was asked for, and the pair is what distinguishes "no policy wanted" from "the
    /// policy this release ships would not load".
    ///
    /// **One swap for the whole set rather than seven fields**, because a mode switch replaces
    /// all of them at once: a reader that caught `walk` from roller beside `stand` from walking
    /// would be told about a robot that does not exist. Swapped by the control loop, which is
    /// the only thing that loads a policy.
    policies: ArcSwap<PolicyNames>,
    /// The per-slot report `robot.policies` serves — paths, origins, and any slot whose override
    /// could not be loaded.
    ///
    /// Beside [`Self::policies`] rather than replacing it: that one is read every time a client
    /// asks which skills exist, on a hot path, and answers with file names alone. This is the
    /// whole picture and is read when somebody asks a question about policies, which is rare.
    /// Swapped together and by the same thread, so the two cannot disagree.
    policy_slots: ArcSwap<Vec<proto::PolicySlot>>,
    /// `[policy] enabled`. A startup constant — nothing switches it at runtime — and it is here
    /// because `robot.policies` has to distinguish a robot that is deliberately holding its pose
    /// from one whose slots merely look empty.
    policy_enabled: bool,
    trial_profile: bool,
    /// The config file this robot was started with, for the two calls that write it.
    ///
    /// Everything else here reads config once at startup and keeps what it parsed. `pad.bind` has
    /// to write, because `padd` re-reads `[pad]` from the file every second — a binding held only
    /// in memory would be reverted before anybody let go of the phone.
    config_path: PathBuf,
    servo_directions: Vec<i8>,
    leg_ids_mirrored: bool,
    leg_mapping_pending: AtomicBool,
    servo_protocol: params::BusProtocol,
    /// Whether this robot can make a sound at all: audio enabled, and a bank with wavs in
    /// it. Same job as the `policy_*` fields above — false is "this robot cannot do that",
    /// which is what lets `dispatch` refuse a `robot.sound` with a reason instead of
    /// accepting it into silence. Read once at startup, like the policies: the postinstall
    /// renders the bank and restarts robotd, so a bank cannot appear under a running one.
    has_voice: bool,
    /// Whether a theremin can be picked up: the params allow one, and the depth stream is
    /// actually delivering frames. Published by the loop rather than read once at startup,
    /// because unlike a voice bank the sensor comes and goes — `tofd` restarts, the ToF
    /// drops off the I²C bus — and an accepted theremin on a duck with no depth is a
    /// feature that silently does nothing.
    theremin_ready: AtomicBool,
    /// Whether `[theremin] enabled` allows an instrument at all, and there is a voice to play
    /// it in. Read once at startup, like the policies — and kept separate from
    /// [`State::theremin_ready`] so that the refusal can name the switch. Off is the default,
    /// so "the feature is not turned on" is the answer most of these refusals want, and
    /// sending that person to look at `tofd` wastes their evening.
    theremin_allowed: bool,
    /// Whether this robot's config allows it to sing with others. Read once at startup, like the
    /// policies: `[chorale] accept`, false by default.
    chorale_accepted: bool,
    /// `walk` or `roller`, as `robot.mode` reports it.
    ///
    /// Not constant any more: `robot.setMode` switches it while the robot runs, so this is stored
    /// rather than read from the params it started as. An `AtomicU8` over [`Mode`] because it is
    /// read on the IPC side and written by the control loop, and there is nothing to allocate.
    mode: AtomicU8,
    /// Published by the loop so the IPC side can answer without consulting it.
    fallen: AtomicBool,
    /// The policy is driving and has been asked for a non-zero velocity.
    moving: AtomicBool,
    /// Torque is on and the joints are at the home pose, so the policy can drive.
    ///
    /// False covers two different states on purpose — never brought up, and ramping — because a
    /// client can act on neither: the answer to both is "wait, or press Start". The journal
    /// distinguishes them.
    homed: AtomicBool,
    /// Whether the control loop can consume robot.do on the current drive. An active
    /// balance handoff can qualify a drive without confirming the static HOME pose.
    skills_ready: AtomicBool,

    /// The duck is parked in its seat, latched there by `sit_toggle`.
    ///
    /// **Published because "stand up" means two different calls.** A duck on its feet stands with
    /// `robot.init`; a duck in the seat is *held* there by a latch this daemon drives, and `init`
    /// argues with it rather than winning. What ends a sit is `robot.do sit_toggle`, and a client
    /// cannot know which of the two to send without this — the playground sent `init` at a seated
    /// duck and watched the two fight.
    ///
    /// Not `busy`: a seated duck is parked, not travelling, which is the distinction
    /// [`control::Controller::busy`] already draws.
    sitting: AtomicBool,

    period_us: u64,
    min_achieved_hz: f64,
    stall_periods: u32,
    max_consecutive_errors: u32,
    force_unhealthy: bool,
    force_busy: bool,
    imu_runtime: proto::ImuRuntime,
    imu_simulated: AtomicBool,
}

fn imu_runtime_identity(params: &Params, config_path: &std::path::Path) -> proto::ImuRuntime {
    let imu = &params.bus.imu;
    let model = imu.model;
    let driver = match imu.source {
        params::ImuSourceKind::ImuDxl => Some("zelux.imu.imu-dxl"),
        params::ImuSourceKind::Embedded => Some("zelux.imu.legacy-embedded"),
        // External IPC producer owns its own driver identity; do not invent one here.
        _ => None,
    };
    proto::ImuRuntime {
        instance_id: format!(
            "{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
        ),
        source: serde_json::to_value(imu.source)
            .expect("source serializes")
            .as_str()
            .expect("source string")
            .to_owned(),
        model: model.map(|m| m.id().to_owned()),
        driver_id: driver.map(str::to_owned),
        driver_version: driver.map(|_| env!("CARGO_PKG_VERSION").to_owned()),
        mount_profile: model.map(|m| m.mount_profile().to_owned()),
        mount_wxyz: if imu.source == params::ImuSourceKind::ImuDxl {
            imu.resolve_mount(params.bus.protocol).ok()
        } else {
            None
        },
        revision: robotd_params::imu_management::revision(params.bus.protocol, imu),
        config_path: std::fs::canonicalize(config_path).unwrap_or_else(|_| config_path.to_owned()),
        simulated: false,
    }
}

impl RobotState {
    fn new(
        params: &Params,
        config_path: &std::path::Path,
        force_unhealthy: bool,
        force_busy: bool,
    ) -> Self {
        Self {
            started: Instant::now(),
            imu_runtime: imu_runtime_identity(params, config_path),
            servo_directions: params.bus.feetech.directions.clone(),
            leg_ids_mirrored: params.bus.feetech.leg_ids_mirrored,
            leg_mapping_pending: AtomicBool::new(false),
            servo_protocol: params.bus.protocol,
            imu_simulated: AtomicBool::new(false),
            ticks: AtomicU64::new(0),
            missed: AtomicU64::new(0),
            last_tick_us: AtomicU64::new(0),
            last_servo_sample_us: AtomicU64::new(0),
            achieved_hz: AtomicU64::new(0),
            consecutive_errors: AtomicU32::new(0),
            startup_bus_failures: AtomicU32::new(0),
            battery_v: AtomicU64::new(0),
            execution: ArcSwapOption::empty(),
            walk_trace: Mutex::new(trial_safety::WalkTrace::default()),
            recovery: Mutex::default(),
            battery_raw_v: AtomicU64::new(0),
            battery_sample_us: AtomicU64::new(0),
            motor_max_c: AtomicU64::new(0),
            motor_mean_c: AtomicU64::new(0),
            motor_hottest: AtomicU32::new(0),
            cpu_temp_c: AtomicU64::new(0),
            imu_stale_blocks: AtomicU64::new(0),
            imu_stale_run: AtomicU64::new(0),
            imu_ready: AtomicBool::new(false),
            shutdown: AtomicBool::new(false),
            servo_maintenance: servo_maintenance::ServoMaintenanceQueue::new(),
            servo_session: Mutex::new(None),
            driver_session: Mutex::new(DriverLease::default()),
            servo_session_active: AtomicBool::new(false),
            servo_maintenance_torque_off: AtomicBool::new(false),
            protocol_restart_relaxed: AtomicBool::new(false),
            servo_bus_protocol: match params.bus.protocol {
                params::BusProtocol::Dynamixel2 => "dynamixel2".to_owned(),
                params::BusProtocol::FeetechSts => "feetech-sts".to_owned(),
            },
            state_tx: tokio::sync::broadcast::Sender::new(STATE_BUFFER),
            chorale_tx: tokio::sync::broadcast::Sender::new(8),
            policy_error: ArcSwapOption::empty(),
            policy_change_error: ArcSwapOption::empty(),
            policies: ArcSwap::from_pointee(PolicyNames::of(&params.policy.resolved())),
            policy_slots: ArcSwap::from_pointee(slot_report(
                &params.policy,
                &params.policy.resolved(),
                &SlotErrors::default(),
            )),
            policy_enabled: params.policy.enabled,
            trial_profile: params.policy.profile.is_hd1910(),
            config_path: config_path.to_owned(),
            has_voice: params.audio.enabled && has_any_wav(&params.audio.bank),
            theremin_ready: AtomicBool::new(false),
            theremin_allowed: params.theremin.enabled && params.audio.enabled,
            chorale_accepted: params.chorale.accept,
            mode: AtomicU8::new(mode_code(params.policy.mode)),
            fallen: AtomicBool::new(false),
            moving: AtomicBool::new(false),
            homed: AtomicBool::new(false),
            skills_ready: AtomicBool::new(false),
            sitting: AtomicBool::new(false),
            period_us: params.period().as_micros() as u64,
            min_achieved_hz: params.update_gate.min_achieved_hz,
            stall_periods: params.update_gate.stall_periods,
            max_consecutive_errors: params.update_gate.max_consecutive_errors,
            force_unhealthy,
            force_busy,
        }
    }

    fn health(&self) -> proto::HealthResult {
        // Everything the robot can say about itself, attached to every answer whatever the
        // verdict — and consulted by none of the checks below.
        //
        // Two separate jobs in one method, deliberately. `healthy`/`degraded` are the update
        // system's inputs and may only reflect what a *release* can be blamed for. The rest
        // is a description of the robot for whoever is looking at it, and it travels on the
        // same answer because a robot behaving oddly is asked exactly one question, once.
        let describe =
            |healthy: bool, degraded: bool, reason: Option<String>| proto::HealthResult {
                healthy,
                degraded,
                reason,
                execution: self.execution.load_full().map(|v| (*v).clone()),
                battery: self.battery(),
                motors: self.motor_thermal(),
                cpu_temp_c: {
                    // Zero is "never read", the same sentinel the battery uses: a board at
                    // 0 °C is a sensor that is not there, not a cold robot.
                    let c = f64::from_bits(self.cpu_temp_c.load(Ordering::Relaxed));
                    (c > 0.0).then_some(c)
                },
                control_loop: Some(self.loop_health()),
                bus: proto::BusHealth {
                    consecutive_errors: self.consecutive_errors.load(Ordering::Relaxed),
                    startup_failures: self.startup_bus_failures.load(Ordering::Relaxed),
                },
                imu_runtime: Some(proto::ImuRuntime {
                    simulated: self.imu_simulated.load(Ordering::Relaxed),
                    ..self.imu_runtime.clone()
                }),
                imu: Some(proto::ImuHealth {
                    ready: self.imu_ready.load(Ordering::Relaxed),
                    stale_blocks: self.imu_stale_blocks.load(Ordering::Relaxed),
                    consecutive_stale_blocks: self.imu_stale_run.load(Ordering::Relaxed),
                }),
            };

        let unhealthy = |reason: String| describe(false, false, Some(reason));
        // Not healthy, but not the release's fault either — see `HealthResult::degraded`.
        let degraded = |reason: String| describe(false, true, Some(reason));

        if self.force_unhealthy {
            return unhealthy("forced unhealthy by --unhealthy".into());
        }

        // "Starting" is not "started". The gate polls, so it will see the transition.
        if self.ticks.load(Ordering::Relaxed) == 0 {
            // Distinguish "starting" from "cannot see a robot". Both mean no ticks, but only
            // one of them is going to resolve on its own, and the update system quotes this
            // string as the reason it rolled a release back — so it has to name the cause.
            let waiting = self.startup_bus_failures.load(Ordering::Relaxed);
            if waiting > 0 {
                // Degraded, not unhealthy: an unpowered bench board must not roll back every
                // release shipped to it. The bus not answering is the same before and after.
                return degraded(format!(
                    "no robot on the motor bus after {waiting} attempts; \
                     is servo power on and the bus wired?"
                ));
            }
            return unhealthy("control loop has not completed a cycle yet".into());
        }

        // A daemon that came up but cannot run its policy is not healthy, however well the
        // loop is ticking. This is what makes the updater roll back a release whose bundle
        // is wrong, instead of leaving a robot that holds a pose and never walks again.
        if let Some(reason) = self.policy_error.load_full() {
            return unhealthy(format!("policy unavailable: {reason}"));
        }
        if let Some(execution) = self.execution.load_full()
            && let Some(fault) = &execution.fault
        {
            return degraded(format!("execution fault: {fault}"));
        }

        // A slot running its default because an override would not load. Degraded rather than
        // unhealthy, and the distinction is load-bearing: this is a property of the *board* —
        // somebody's file is missing — so reverting the daemon cannot fix it, and gating on it
        // would make every subsequent release fail its health check over a stale config line.
        // The robot walks; it walks with the policy it shipped with, and says so.
        let fell_back = self.policy_slots.load();
        let mut fell_back = fell_back
            .iter()
            .filter_map(|slot| slot.error.as_ref().map(|e| format!("{}: {e}", slot.slot)))
            .peekable();
        if fell_back.peek().is_some() {
            return degraded(format!(
                "using the default policy where an override would not load — {}",
                fell_back.collect::<Vec<_>>().join("; ")
            ));
        }

        // A reload or a reset that would not build. Same verdict and the same reasoning as the
        // slots above: the robot kept the policy it had, so it walks, and no release the update
        // gate could revert to would change the outcome.
        if let Some(reason) = self.policy_change_error.load_full() {
            return degraded(format!("the last policy change did not take — {reason}"));
        }

        let errors = self.consecutive_errors.load(Ordering::Relaxed);
        if errors >= self.max_consecutive_errors {
            return unhealthy(format!("{errors} consecutive bus read failures"));
        }

        // A wedged loop stops stamping. This is what turns a hung control thread into an
        // honest answer instead of a socket that keeps saying "healthy" forever.
        let now_us = self.started.elapsed().as_micros() as u64;
        let stale_us = now_us.saturating_sub(self.last_tick_us.load(Ordering::Relaxed));
        let stall_limit_us = self.period_us.saturating_mul(self.stall_periods as u64);
        if stale_us > stall_limit_us {
            return unhealthy(format!("control loop stalled for {} ms", stale_us / 1000));
        }

        let hz = f64::from_bits(self.achieved_hz.load(Ordering::Relaxed));
        if hz > 0.0 && hz < self.min_achieved_hz {
            return unhealthy(format!(
                "control loop at {hz:.1} Hz, below the {:.1} Hz floor",
                self.min_achieved_hz
            ));
        }

        describe(true, false, None)
    }

    /// The loop's own numbers, as the readout reports them.
    fn loop_health(&self) -> proto::LoopHealth {
        let hz = f64::from_bits(self.achieved_hz.load(Ordering::Relaxed));
        let now_us = self.started.elapsed().as_micros() as u64;
        proto::LoopHealth {
            target_hz: 1_000_000.0 / self.period_us as f64,
            // Zero is the "no window has closed yet" sentinel, not a measured rate.
            achieved_hz: (hz > 0.0).then_some(hz),
            ticks: self.ticks.load(Ordering::Relaxed),
            missed: self.missed.load(Ordering::Relaxed),
            last_tick_age_ms: now_us.saturating_sub(self.last_tick_us.load(Ordering::Relaxed))
                / 1000,
        }
    }

    /// The hottest servo of the last thermal sample, or `None` before the first one.
    fn motor_thermal(&self) -> Option<proto::MotorThermal> {
        let max_c = f64::from_bits(self.motor_max_c.load(Ordering::Relaxed));
        if max_c <= 0.0 {
            return None;
        }
        let hottest = self.motor_hottest.load(Ordering::Relaxed) as usize;
        Some(proto::MotorThermal {
            hottest: duck_control::JOINT_NAMES
                .get(hottest)
                .unwrap_or(&"unknown")
                .to_string(),
            max_c,
            mean_c: f64::from_bits(self.motor_mean_c.load(Ordering::Relaxed)),
        })
    }

    /// The last battery reading, mapped to a percentage — or `None` if there has not been
    /// one.
    ///
    /// Zero is the "never read" sentinel rather than a measurement: the atomic starts there,
    /// and a robot whose bus cannot answer never leaves it. Reporting that as `0.00 V, 0%`
    /// would put a flat-battery warning in front of anyone whose robot has been up for less
    /// than a second.
    fn battery(&self) -> Option<proto::Battery> {
        let volts = f64::from_bits(self.battery_v.load(Ordering::Relaxed));
        (volts > 0.0).then(|| proto::Battery {
            volts,
            percent: duck_control::battery_percent(volts),
        })
    }

    fn safe_to_restart(&self) -> proto::SafeToRestartResult {
        if self.recovery.lock().unwrap().active() {
            return proto::SafeToRestartResult {
                safe: false,
                reason: Some("ground recovery owns the standing posture".into()),
            };
        }
        if self.force_busy {
            return proto::SafeToRestartResult {
                safe: false,
                reason: Some("forced busy by --busy".into()),
            };
        }
        if self.servo_session_active.load(Ordering::Acquire) {
            return proto::SafeToRestartResult {
                safe: false,
                reason: Some("a Studio servo-maintenance session is active".into()),
            };
        }
        // Restarting motor control mid-stride is how a robot falls over
        // (`updater-design.md` §7.2). A robot that is merely standing, or already down, is
        // safe to interrupt — it is going nowhere either way.
        if self.moving.load(Ordering::Relaxed) && !self.fallen.load(Ordering::Relaxed) {
            return proto::SafeToRestartResult {
                safe: false,
                reason: Some("the robot is walking".into()),
            };
        }
        proto::SafeToRestartResult {
            safe: true,
            reason: None,
        }
    }
}

#[tokio::main]
async fn main() -> ExitCode {
    // Rust ignores SIGPIPE, which turns `robotd ... | head` into a panic.
    unsafe { libc::signal(libc::SIGPIPE, libc::SIG_DFL) };

    let args = Args::parse();

    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .with_writer(std::io::stderr)
        .init();

    let explicit = args.params.is_some();
    let params_path = args
        .params
        .clone()
        .unwrap_or_else(|| PathBuf::from(params::DEFAULT_PATH));
    let mut params = match Params::load(&params_path, explicit) {
        Ok(params) => params,
        Err(e) => {
            tracing::error!(error = %e, "bad params");
            return ExitCode::FAILURE;
        }
    };
    if let Some(port) = args.port.clone() {
        params.bus.port = port;
    }
    if args.no_policy {
        params.policy.enabled = false;
    }

    if let Some(Command::Init { duration }) = args.command {
        // init opens the motor bus itself. Keep ownership until the whole ramp returns,
        // so neither a daemon nor another init can join it partway through.
        let _instance_lock = match claim_lock(&args.socket) {
            Ok(lock) => lock,
            Err(e) => {
                tracing::error!(path = %args.socket.display(), error = %e, "cannot claim robot IPC socket");
                return ExitCode::FAILURE;
            }
        };
        duck_ipc_proto::log_startup_identity!("robotd");
        return run_init(&params, duration);
    }

    // Own the endpoint before publishing an identity or starting a thread that can touch
    // the motors. Keep the lock through control-thread shutdown and socket cleanup.
    let (_instance_lock, listener) = match claim_socket(&args.socket).await {
        Ok(owned) => owned,
        Err(e) => {
            tracing::error!(path = %args.socket.display(), error = %e, "cannot claim robot IPC socket");
            return ExitCode::FAILURE;
        }
    };
    duck_ipc_proto::log_startup_identity!("robotd");

    let state = Arc::new(RobotState::new(
        &params,
        &params_path,
        args.unhealthy,
        args.busy,
    ));

    state
        .imu_simulated
        .store(args.fake || args.sim.is_some(), Ordering::Relaxed);

    if args.unhealthy {
        tracing::warn!("--unhealthy: will report unhealthy, so updates will roll back");
    }
    if args.busy {
        tracing::warn!("--busy: will refuse restarts, so updates will be held off");
    }

    let intents = Arc::new(Intents::new());

    // The real thing. `setsid` detaches the command from this process's cgroup, so the
    // poweroff proceeds while systemd is busy killing robotd itself.
    let poweroff: PowerOff = Arc::new(|| {
        let result = std::process::Command::new("setsid")
            .args(["sh", "-c", "systemctl poweroff"])
            .spawn();
        if let Err(e) = result {
            tracing::error!(error = %e, "cannot power off");
        }
    });

    let control = match spawn_control_thread(
        &args,
        &params,
        Arc::clone(&state),
        Arc::clone(&intents),
        poweroff,
    ) {
        Ok(handle) => handle,
        Err(e) => {
            tracing::error!(error = %e, "cannot start the control loop");
            return ExitCode::FAILURE;
        }
    };

    let serving = serve(
        Arc::clone(&state),
        Arc::clone(&intents),
        listener,
        args.socket.clone(),
    );
    let mut code = ExitCode::SUCCESS;
    tokio::select! {
        result = serving => {
            if let Err(e) = result {
                tracing::error!(error = %e, "IPC server stopped");
                code = ExitCode::FAILURE;
            }
        }
        _ = shutdown() => tracing::info!("shutting down"),
    }

    // Ask the loop to stop and let it finish the tick it is in, rather than aborting
    // mid-transaction and leaving a half-written packet on the bus.
    state.shutdown.store(true, Ordering::Relaxed);
    let _ = control.join();
    let _ = std::fs::remove_file(&args.socket);
    code
}

/// Enable torque and ramp to the home pose.
#[cfg(target_os = "linux")]
fn run_init(params: &Params, duration: Duration) -> ExitCode {
    // The same open as the daemon's, replacement adoption included: `init` is what someone
    // reaches for right after a motor swap, and it must not be the one path that refuses the
    // new servo.
    let protocol = match bus_protocol(&params.bus, params.policy.profile) {
        Ok(protocol) => protocol,
        Err(e) => {
            tracing::error!(error = %e, "invalid [bus] parameters");
            return ExitCode::FAILURE;
        }
    };
    // Initialization only positions motors; it must not require any IMU device on the servo bus.
    let Some(mut io) = open_bus(&params.bus.port, &protocol, false, 0) else {
        return ExitCode::FAILURE;
    };
    if let Err(e) = io.set_torque(true) {
        tracing::error!(error = %e, "cannot enable torque");
        return ExitCode::FAILURE;
    }
    // Before the ramp, not after: position_p_gain is a RAM register that survives this
    // process, so whatever was written last is what the robot stands up with. A previous fall
    // leaves `gain_limp` (50) there, and `init` would then take the robot to its home pose at
    // a third of the intended stiffness — soft enough to be a fall risk in the one command
    // whose whole job is establishing a known state.
    //
    // `robotd`'s control loop sets its own gain on the first tick, so this only governs the
    // ramp and the window before the daemon starts — which is exactly the window where the
    // robot is standing up unsupported.
    if let Err(e) = io.set_gain(params.policy.gain) {
        tracing::error!(error = %e, gain = params.policy.gain, "cannot set the position gain");
        return ExitCode::FAILURE;
    }
    if let Err(e) = io.interpolate_to(&DEFAULT_POSITION, duration, Duration::from_millis(20)) {
        tracing::error!(error = %e, "interpolation to the home pose failed");
        return ExitCode::FAILURE;
    }
    tracing::warn!(?duration, "at home pose, torque enabled");
    ExitCode::SUCCESS
}

#[cfg(not(target_os = "linux"))]
fn run_init(_params: &Params, _duration: Duration) -> ExitCode {
    tracing::error!("init needs a real bus; this build is not on the robot");
    ExitCode::FAILURE
}

/// Start the control loop on its own OS thread, with its own current-thread runtime.
///
/// Its own thread because the bus read is *blocking* serial I/O — on a shared runtime it
/// would occupy a worker for the duration of every transaction. Its own runtime so IPC work
/// can never be scheduled in front of a tick. This mirrors the prototype, where the loop
/// likewise had a runtime to itself and everything else lived on threads.
fn spawn_control_thread(
    args: &Args,
    params: &Params,
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    poweroff: PowerOff,
) -> std::io::Result<std::thread::JoinHandle<()>> {
    let period = params.period();
    let fake = args.fake;
    let sim = args.sim.clone();
    let port = params.bus.port.clone();
    let mut params = params.clone();
    if fake || sim.is_some() {
        // The fake and MuJoCo backends provide synthetic IMU readings through RobotIo; never
        // bind the physical robot's local IMU socket for a simulated body.
        params.bus.imu.source = params::ImuSourceKind::Embedded;
    }
    // So a reload can re-read `[policy]` without a restart. The path rather than the loaded
    // params, because the point is to pick up what has been written since.
    let params_path = args
        .params
        .clone()
        .unwrap_or_else(|| PathBuf::from(params::DEFAULT_PATH));

    std::thread::Builder::new()
        .name("control".into())
        .spawn(move || {
            let runtime = match tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build()
            {
                Ok(runtime) => runtime,
                Err(e) => {
                    tracing::error!(error = %e, "cannot build the control runtime");
                    return;
                }
            };

            if fake {
                tracing::warn!("--fake: no bus, no robot");
                runtime.block_on(control_loop(
                    FakeIo::at(DEFAULT_POSITION),
                    state,
                    intents,
                    params,
                    params_path,
                    period,
                    poweroff,
                ));
                return;
            }

            // No `open_bus_waiting` equivalent, deliberately: `RemoteIo` connects lazily and
            // reconnects on every tick, so a duck started before its simulator simply reports
            // unhealthy until the simulator answers — which is what a robot with no power on the
            // bus does too, by a different route.
            if let Some(addr) = sim {
                tracing::warn!(%addr, "--sim: the body is in MuJoCo");
                runtime.block_on(control_loop(
                    duck_control::sim::RemoteIo::at(addr),
                    state,
                    intents,
                    params,
                    params_path,
                    period,
                    poweroff,
                ));
                return;
            }

            // Waiting, not one shot. `open_bus` verifies motor registers, which means it
            // talks to the servos — so on an unpowered board it fails and this used to fall
            // straight off the end of the thread. No control loop was ever created, and
            // because nothing had been *attempted* the health reason was the bland "control
            // loop has not completed a cycle yet", forever, whatever happened to the robot
            // afterwards. Retrying the read alone was not enough: execution never got there.
            // Refused here rather than retried: a direction list of the wrong length does not
            // fix itself, and waiting on it would read as "servo power is off".
            let protocol = match bus_protocol(&params.bus, params.policy.profile) {
                Ok(protocol) => protocol,
                Err(e) => {
                    tracing::error!(error = %e, "invalid [bus] parameters; no control loop");
                    return;
                }
            };
            let adapter = if params.bus.imu.source == params::ImuSourceKind::ImuDxl {
                let mount = match params.bus.imu.resolve_mount(params.bus.protocol) {
                    Ok(mount) => mount,
                    Err(error) => {
                        tracing::error!(%error, "invalid IMU model/mount; bus remains unopened");
                        return;
                    }
                };
                use duck_control::imu_dxl::ImuDxl;
                let max_age = Duration::from_millis(params.bus.imu.max_age_ms);
                let imu = match params.bus.imu.model {
                    Some(params::ImuModel::QingmuB1) => ImuDxl::b1(mount, max_age),
                    Some(params::ImuModel::QingmuA1) | None => ImuDxl::md1030(mount, max_age),
                };
                match imu {
                    Ok(imu) => Some(imu),
                    Err(error) => {
                        tracing::error!(%error, "invalid IMU-DXL configuration; bus remains unopened");
                        return;
                    }
                }
            } else {
                None
            };
            #[cfg(not(target_os = "linux"))]
            let _ = adapter;
            let embedded_imu = params.bus.imu.source == params::ImuSourceKind::Embedded;
            runtime.block_on(async move {
                if let Some(io) = open_bus_waiting(&port, &protocol, embedded_imu, &state).await {
                    #[cfg(target_os = "linux")]
                    let mut io = io;
                    #[cfg(target_os = "linux")]
                    if let Some(adapter) = adapter {
                        io.install_imu_dxl(adapter);
                        tracing::info!(
                            driver = duck_control::imu_dxl::DRIVER_ID,
                            model = params.bus.imu.model.map_or("legacy-explicit", |m| m.id()),
                            mount_profile = params.bus.imu.model.map_or("legacy-explicit", |m| m.mount_profile()),
                            "IMU-DXL uses sole motor-bus controller"
                        );
                    }
                    control_loop(io, state, intents, params, params_path, period, poweroff).await;
                }
            });
        })
}

/// The real bus on the board; a fake elsewhere, so `open_bus_waiting` has one signature.
#[cfg(target_os = "linux")]
type BusIo = duck_control::bus_select::AnyBus;
#[cfg(not(target_os = "linux"))]
type BusIo = FakeIo;

/// Open and verify the bus, waiting for a robot to answer.
///
/// Same reasoning as [`adopt_startup_pose`], one step earlier: an unpowered board cannot
/// pass `check_registers`, and that is a condition someone fixes by flipping a switch, not
/// one to abandon the control loop over.
///
/// Returns `None` only if shutdown is requested while waiting.
async fn open_bus_waiting(
    port: &str,
    protocol: &BusProtocol,
    embedded_imu: bool,
    state: &RobotState,
) -> Option<BusIo> {
    let mut attempt = 0u32;

    while !state.shutdown.load(Ordering::Relaxed) {
        // Logging lives in `open_bus`, which is chatty by design on the first attempt and
        // quiet thereafter — a board waiting overnight must not fill the journal.
        if let Some(io) = open_bus(port, protocol, embedded_imu, attempt) {
            state.startup_bus_failures.store(0, Ordering::Relaxed);
            return Some(io);
        }
        attempt += 1;
        // Published before sleeping, so `robot.health` can name the cause immediately.
        state.startup_bus_failures.store(attempt, Ordering::Relaxed);

        // Nothing to retry on a platform that has no bus at all.
        if !cfg!(target_os = "linux") {
            return None;
        }
        tokio::time::sleep(STARTUP_RETRY_INTERVAL).await;
    }

    None
}

/// Open and verify the bus, or explain why not.
#[cfg(target_os = "linux")]
fn open_bus(port: &str, protocol: &BusProtocol, embedded_imu: bool, attempt: u32) -> Option<BusIo> {
    // First attempt and every thirtieth — about one line per 30 s while waiting.
    let loud = attempt == 0 || attempt.is_multiple_of(STARTUP_READ_LOG_EVERY);

    let mut io = match BusIo::open_with_embedded_imu(port, protocol, embedded_imu) {
        Ok(io) => io,
        Err(e) => {
            if loud {
                tracing::error!(error = %e, port, attempt, "cannot open the bus; waiting");
            }
            return None;
        }
    };
    if !adopt_missing_servo(&mut io, loud) {
        return None;
    }
    match io.check_registers() {
        Ok(0) => tracing::info!(
            protocol = io.protocol_name(),
            "motor registers already correct"
        ),
        Ok(n) => tracing::warn!(corrected = n, "motor registers corrected"),
        Err(e) => {
            if loud {
                tracing::error!(
                    error = %e,
                    attempt,
                    "motor register check failed; waiting, is servo power on?"
                );
            }
            return None;
        }
    }
    Some(io)
}

/// `[bus]` as the type the bus layer takes.
///
/// The parameter crate holds plain values and does not link the control crate, so the checks
/// that need to know what a joint is — one direction per joint, each of them ±1 — happen here.
fn bus_protocol(bus: &params::Bus, profile: params::PolicyProfile) -> Result<BusProtocol, String> {
    Ok(match bus.protocol {
        params::BusProtocol::Dynamixel2 => BusProtocol::Dynamixel2,
        params::BusProtocol::FeetechSts => BusProtocol::FeetechSts({
            let mut config = FeetechConfig::new(bus.feetech.p_scale, &bus.feetech.directions)?
                .with_leg_mapping(bus.feetech.leg_ids_mirrored);
            if profile.is_hd1910() {
                config = config.with_hd1910_limits(&bus.feetech.measured_limits_deg)?;
            }
            config
        }),
    })
}

/// The motor-swap path: if exactly one expected servo is silent and a factory-fresh one
/// answers instead, flash the new one as the missing joint.
///
/// A ping census of the fifteen expected IDs is all a complete bus pays for this. The
/// factory-defaults probe — which reopens the port at 57 600 baud — only runs once a single
/// servo is known to be missing, so an ordinary boot never scans for anything.
///
/// Returns whether the bus is worth checking further. `false` is "keep waiting": every servo
/// unpowered, a servo missing with nothing fresh to replace it, or two missing at once, which
/// cannot be told apart and is left to a human.
#[cfg(target_os = "linux")]
fn adopt_missing_servo(io: &mut BusIo, loud: bool) -> bool {
    use duck_control::bus::replacement_target;

    let missing = match io.missing_servos() {
        Ok(missing) => missing,
        Err(e) => {
            if loud {
                tracing::error!(error = %e, "cannot ping the servos; waiting, is servo power on?");
            }
            return false;
        }
    };
    if missing.is_empty() {
        return true;
    }
    if missing.len() == duck_control::NUM_JOINTS {
        // Not a swap, just no power yet; `check_registers` below says so in the words people
        // already know.
        return true;
    }
    let Some(id) = replacement_target(&missing) else {
        if loud {
            tracing::error!(
                ?missing,
                "several servos are missing; a replacement can only be adopted one at a time, waiting"
            );
        }
        return false;
    };
    match io.adopt_replacement(id) {
        Ok(true) => true,
        Ok(false) => {
            if loud {
                tracing::error!(
                    id,
                    "servo missing and nothing answers at factory defaults (id 1, 57600 baud); \
                     is it plugged in? waiting"
                );
            }
            false
        }
        Err(e) => {
            if loud {
                tracing::error!(error = %e, id, "adopting the replacement servo failed; waiting");
            }
            false
        }
    }
}

#[cfg(not(target_os = "linux"))]
fn open_bus(
    _port: &str,
    _protocol: &BusProtocol,
    _embedded_imu: bool,
    _attempt: u32,
) -> Option<BusIo> {
    tracing::error!("no bus on this platform; use --fake");
    None
}

/// How long to wait between attempts to read the startup pose.
///
/// A second, not a control period: the read itself already carries a 30 ms bus timeout, and
/// a board waiting for someone to switch servo power on is not in a hurry. Fast enough that
/// powering the robot brings it up while your hand is still on the switch.
const STARTUP_RETRY_INTERVAL: Duration = Duration::from_secs(1);

/// Log one waiting line, then one every this many attempts — about one per 30 s.
const STARTUP_READ_LOG_EVERY: u32 = 30;

/// Adopt the pose the robot is already in, waiting for the bus to answer.
///
/// Never move on start: the servos hold their last commanded goal while this process is
/// dead, so a restart mid-update leaves a standing robot standing, with no gap. That
/// requires a successful read, so there is nothing to command until one lands.
///
/// This used to be a single read that logged and returned on failure — which killed the
/// control thread for the life of the process. `robotd` stayed up and kept answering the
/// socket, so a board booted before its servos were powered was permanently inert: powering
/// them changed nothing and only `systemctl restart robotd` helped, with no hint anywhere
/// that a restart was what was needed. Retrying makes the ordinary order of operations —
/// power the board, then power the servos — just work.
///
/// Read through `Safety` rather than the bus directly: safety owns the only `RobotIo`, so
/// this is the only way to reach it, and going through it keeps that invariant intact even
/// for the one read that happens before the loop starts.
///
/// Returns `None` only if shutdown is requested while waiting.
/// How far the robot has got towards being drivable.
///
/// This is what made pressing Start on a fresh robot do nothing visible: the policy ran, the loop
/// wrote positions, and the servos ignored them because they had no torque. Torque came from
/// `robotd init` — a separate subcommand that opens the motor bus itself, so it needs the daemon
/// stopped, and which appeared in no documentation.
///
/// The invariant the old design protected is narrower than "never touch torque", and it survives
/// intact: **nothing here runs because a process started.** A `robotd` restarted by an update finds
/// `Limp`, writes nothing new, and leaves a standing robot standing. Only an explicit
/// `robot.enable` moves it on, which is a human pressing Start.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Bringup {
    /// No torque asked for yet. The loop still reads, publishes and holds — it just cannot make the
    /// robot do anything, which is the correct state for a robot nobody has asked to move.
    Limp,
    /// Torque is on and the joints are ramping to the home pose. The policy does not drive yet: it
    /// would be stepping from wherever the robot was slumped, which is exactly the lurch the ramp
    /// exists to avoid.
    Homing {
        from: [f64; NUM_JOINTS],
        since: Instant,
    },
    /// At the home pose with torque on. The policy drives when enabled.
    Ready,
}

impl Bringup {
    /// Runtime readiness is independent of gravity: skills intentionally tip the body.
    /// Upright admission is checked when enabling, not on every running tick.
    fn ready_to_drive(self, home_ready: bool, balance_handoff: bool) -> bool {
        self == Self::Ready && (home_ready || balance_handoff)
    }

    /// The interpolated target for this tick, or `None` once the ramp is done.
    ///
    /// Linear, like `DynamixelIo::interpolate_to` which `robotd init` uses — same shape, except this
    /// one is computed per tick instead of blocking the thread, because here the loop is running.
    fn homing_target(&self, now: Instant) -> Option<[f64; NUM_JOINTS]> {
        let Bringup::Homing { from, since } = self else {
            return None;
        };
        let t = now.duration_since(*since).as_secs_f64() / HOME_RAMP.as_secs_f64();
        if t >= 1.0 {
            return None;
        }
        let mut target = [0.0; NUM_JOINTS];
        for (i, slot) in target.iter_mut().enumerate() {
            *slot = from[i] + (DEFAULT_POSITION[i] - from[i]) * t;
        }
        Some(target)
    }
}

/// One low-pass step toward `target`.
///
/// A non-finite target is dropped, not folded in: `ema += α·(inf − ema)` is `inf` on this
/// tick and on every tick after, because nothing finite can climb back out of it. The wire
/// can produce one — JSON parses `1e400` as infinity — and the safety layer below refuses
/// non-finite joint targets rather than clamping them, so a single bad `robot.move` would
/// otherwise freeze the robot on its hold pose until reboot.
fn slew(ema: &mut f64, target: f64, alpha: f64) {
    if target.is_finite() {
        *ema += alpha * (target - *ema);
    }
}

async fn adopt_startup_pose<T: RobotIo>(
    safety: &mut Safety<T>,
    state: &RobotState,
    period: Duration,
) -> Option<[f64; NUM_JOINTS]> {
    let mut attempt = 0u32;

    while !state.shutdown.load(Ordering::Relaxed) {
        match safety.read() {
            Ok(sensors) => {
                state.startup_bus_failures.store(0, Ordering::Relaxed);
                if attempt > 0 {
                    // Only worth a line if it had to wait — otherwise "control loop running"
                    // below already says everything, and this would just double it.
                    tracing::warn!(
                        attempt,
                        hz = 1.0 / period.as_secs_f64(),
                        "the motor bus answered; holding the pose found at startup"
                    );
                }
                return Some(sensors.positions);
            }
            Err(e) => {
                attempt += 1;
                // Published before sleeping, so `robot.health` can name the cause on the
                // very first failure rather than after the first log line.
                state.startup_bus_failures.store(attempt, Ordering::Relaxed);
                if attempt == 1 || attempt.is_multiple_of(STARTUP_READ_LOG_EVERY) {
                    tracing::warn!(
                        error = %e,
                        attempt,
                        "no answer from the motor bus; waiting, not commanding anything"
                    );
                }
                tokio::time::sleep(STARTUP_RETRY_INTERVAL).await;
            }
        }
    }

    None
}

/// The tick.
///
/// ```text
/// read → observe (fall) → gate (deadman) → policy → safety.apply
/// ```
///
/// Safety holds the only `RobotIo`, so everything above it can propose targets and nothing
/// above it can command a motor.
///
/// A policy that failed to load is survivable, and deliberately so: the loop keeps running
/// at rate, holds its pose, and `robot.health` says why. The updater then rolls the release
/// back. The alternative — refusing to start — becomes a crashloop under
/// `Restart=always` and reaches the health gate as `Unreachable`, which blames the wrong
/// thing in the journal.
/// Load one mode's policy bundle, reporting why not.
///
/// `Ok(None)` is "no policy was wanted", which is healthy; `Err` is "one was wanted and could not
/// be loaded", which is not. Collapsing those two would either make a bench robot look broken or
/// let a release with an unusable bundle pass the health gate.
///
/// Separate from [`build_controller`] because two callers want opposite things from a failure.
/// Startup and a mode switch want it recorded as *the* policy error, which is unhealthy and gets
/// the release rolled back. A `robot.loadPolicy` wants the reason handed back so it can keep the
/// controller it already had — a robot must not lose its gait because somebody tried a file.
/// A policy change between being asked for and being applied.
///
/// The networks load on a thread of their own. `Policy::load` validates and warms up every
/// session, which is most of a second on the board, and this loop cannot stop for that: the
/// swap used to happen only at the home pose, where a stalled command stream cost nothing, but
/// a change to a network that is not driving now happens wherever the robot is — mid-sit,
/// mid-stride — and a walking robot whose targets stop arriving for a second falls over.
struct PendingSwap {
    change: intents::PolicyChange,
    /// The config the change asks for, from the one that is running.
    candidate: params::PolicyParams,
    cfg: params::ResolvedPolicy,
    /// The network that was driving when the request landed is one this change replaces. The
    /// robot goes home first and the new controller starts fresh there, as every change used to.
    /// Otherwise the new controller is swapped in wherever the robot is and continues from the
    /// old one's state — see [`Controller::carry_over`].
    disturbs: bool,
    loading: std::sync::mpsc::Receiver<Result<Option<Controller>, String>>,
    /// What the thread came back with, once it has.
    built: Option<Result<Option<Controller>, String>>,
}

impl PendingSwap {
    /// Collect the thread's answer if it has one. Called once a tick; never blocks.
    fn poll(&mut self) {
        if self.built.is_some() {
            return;
        }
        match self.loading.try_recv() {
            Ok(result) => self.built = Some(result),
            Err(std::sync::mpsc::TryRecvError::Empty) => {}
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.built = Some(Err(
                    "the policy loading thread ended without a result".to_owned()
                ))
            }
        }
    }

    fn ready(&self) -> bool {
        self.built.is_some()
    }
}

/// Does a change replace the network that is driving the robot right now?
///
/// The report that made this a question: `policy load walk <file>`, a walk, a sit, then `policy
/// reset walk` — and the robot ramped to home and stood up. The reset was right about the config
/// and wrong about the robot: nothing it changed was running. The `sitstand` network had the
/// robot, and it was the same file before and after.
///
/// So a change is compared against what is driving, by the resolved path of that one network — or
/// the whole skill list when a skill is driving, because a skill is addressed by its index in it.
/// `None` driving, or a network that resolves to the same file, is a change the robot need not
/// move for.
///
/// A reload is the exception, and disturbs whatever is in motion: it exists for the case where
/// every path is unchanged and the bytes behind them are not, so the paths cannot say whether the
/// running network is affected. It is also the one change that is never issued while somebody is
/// trying a gait.
///
/// **A seated robot is disturbed by nothing.** The second report: `robotctl policy update` on a
/// robot sitting on the bench, and it ramped to home and stood up — the update ends in a reload,
/// and the reload took the mode switch's path because the sitstand network was driving. But the
/// home-first ramp exists to stop a network being swapped under a *moving* gait, and a seated
/// robot is parked: the network holds a static pose on a constant flag, and `busy()` already says
/// sitting is not travelling. Swapping bytes under that is exactly what `carry_over` was built
/// for — the seat, the flag and the filter anchor go across, and the next tick holds the same
/// pose from the same place. Standing it up to change a file it was not using was the surprise.
fn change_disturbs(
    driving: Option<&Driving>,
    change: &intents::PolicyChange,
    before: &params::ResolvedPolicy,
    after: &params::ResolvedPolicy,
) -> bool {
    let Some(driving) = driving else {
        return false;
    };
    if matches!(driving, Driving::Seated) {
        return false;
    }
    if matches!(change, intents::PolicyChange::Reload) {
        return true;
    }
    match driving {
        Driving::Walk => before.walk != after.walk,
        Driving::Stand => before.stand != after.stand,
        Driving::SitStand => before.sitstand != after.sitstand,
        Driving::Seated => false,
        Driving::GroundPick => before.ground_pick != after.ground_pick,
        Driving::Skill(_) => before.skills != after.skills,
    }
}

/// The config a change asks for, from the one that is running.
///
/// `None` when it cannot be read — a reload of a file that will not parse — which leaves the robot
/// exactly as it is. It is the caller's file and their mistake to fix, and dropping a working
/// policy set over a syntax error would be the worse of the two outcomes.
fn candidate_params(
    change: &intents::PolicyChange,
    current: &params::PolicyParams,
    params_path: &std::path::Path,
    slot_errors: &mut SlotErrors,
) -> Option<params::PolicyParams> {
    let mut candidate = current.clone();
    match change {
        intents::PolicyChange::Slot { slot, path } => candidate.set_slot(*slot, path.clone()),
        intents::PolicyChange::ResetAll => {
            for slot in Slot::ALL {
                candidate.set_slot(slot, None);
            }
        }
        // Re-read `[policy]` from disk, so a skill added since startup is one this robot has
        // without a restart.
        //
        // **Only `[policy]`, and the mode is kept.** The daemons read their config once at
        // startup and that stays true of everything else here — re-reading `[safety]` or
        // `[control]` under a running loop is a different and much larger promise. The mode is
        // carried over because `robot.setMode` deliberately does not write config: adopting the
        // file's mode here would undo a live switch as a side effect of adding a skill.
        intents::PolicyChange::Reload => match params::Params::load(params_path, false) {
            Ok(fresh) => {
                let mode = candidate.mode;
                candidate = fresh.policy;
                candidate.mode = mode;
                // A file may name a skill this board cannot load; the same check startup runs
                // drops it and reports degraded rather than failing.
                drop_unloadable_overrides(&mut candidate, slot_errors);
            }
            Err(e) => {
                tracing::error!(
                    error = %e,
                    path = %params_path.display(),
                    "reload: config will not parse; keeping what is running"
                );
                return None;
            }
        },
    }
    Some(candidate)
}

fn validate_hd1910_skill(path: &std::path::Path, slot: &str) -> Result<(), PolicyError> {
    let expected = params::policy_profile::skill_sha256(slot)
        .ok_or_else(|| PolicyError::Inference(format!("unsupported HD1910 skill: {slot}")))?;
    duck_control::policy::validate_digest(path, expected)?;
    let contract =
        duck_control::deployment::Contract::load(path).map_err(PolicyError::Inference)?;
    if contract.slot != slot || contract.firmware_p != 5 {
        return Err(PolicyError::Inference(format!(
            "{slot}: exported slot or firmware gain does not match"
        )));
    }
    Ok(())
}

fn try_controller(
    policy_cfg: &params::ResolvedPolicy,
    limp_fall: bool,
) -> Result<Option<Controller>, PolicyError> {
    if !policy_cfg.enabled {
        tracing::warn!("policy disabled; holding the startup pose");
        return Ok(None);
    }
    policy_cfg
        .validate_profile()
        .map_err(PolicyError::Inference)?;
    if policy_cfg.profile.is_hd1910() {
        duck_control::policy::validate_digest(
            &policy_cfg.walk,
            params::policy_profile::HD1910_WALK_SHA256,
        )?;
    }
    if policy_cfg.profile == params::PolicyProfile::Hd1910SkillsV1 {
        for (slot, path) in [
            ("sitstand", policy_cfg.sitstand.as_ref()),
            ("ground_pick", policy_cfg.ground_pick.as_ref()),
        ] {
            if let Some(path) = path {
                validate_hd1910_skill(path, slot)?;
            }
        }
        for skill in &policy_cfg.skills {
            if let Some(path) = skill.resolved_path() {
                validate_hd1910_skill(&path, &skill.name)?;
            }
        }
        if let Some(path) = policy_cfg.sitstand.as_ref() {
            let contract =
                duck_control::deployment::Contract::load(path).map_err(PolicyError::Inference)?;
            if policy_cfg.sitstand_ramp_s != contract.sit_ramp_s
                || policy_cfg.sitstand_rise_s != 1.0
            {
                return Err(PolicyError::Inference(
                    "sitstand requires exported ramp and 1-second rise".into(),
                ));
            }
        }
        if policy_cfg.ground_pick.is_some()
            && (policy_cfg.ground_pick_period != 4.0
                || policy_cfg.ground_pick_end_phase != 0.7
                || policy_cfg.ground_pick_action_scale != 1.0
                || policy_cfg.ground_pick_gain_ratio != 1.0)
        {
            return Err(PolicyError::Inference(
                "ground pick requires exported 4-second cycle, cutoff 0.7 and scale/gain 1".into(),
            ));
        }
    }
    {
        let tuning = Tuning {
            action_scale: policy_cfg.action_scale,
            standing_action_scale: policy_cfg.standing_action_scale,
            standing_gain_ratio: policy_cfg.standing_gain_ratio,
            gain: policy_cfg.gain,
            head_lowpass: policy_cfg.head_lowpass,
            legs_lowpass: policy_cfg.legs_lowpass,
        };
        let skills = SkillTuning {
            ground_pick_period: policy_cfg.ground_pick_period,
            ground_pick_end_phase: policy_cfg.ground_pick_end_phase,
            ground_pick_action_scale: policy_cfg.ground_pick_action_scale,
            ground_pick_gain_ratio: policy_cfg.ground_pick_gain_ratio,
            sitstand_rise_s: policy_cfg.sitstand_rise_s,
            sitstand_ramp_s: policy_cfg.sitstand_ramp_s,
            skills: policy_cfg.skills.clone(),
        };
        let paths = PolicyPaths {
            walk: policy_cfg.walk.clone(),
            stand: policy_cfg.stand.clone(),
            sitstand: policy_cfg.sitstand.clone(),
            ground_pick: policy_cfg.ground_pick.clone(),
            // Only the skills whose file resolves — a slot switched off with `"none"` is
            // already filtered out by `resolved_skills`.
            skills: policy_cfg
                .skills
                .iter()
                .filter_map(|skill| skill.resolved_path())
                .collect(),
        };
        match Policy::load(&paths, DEFAULT_STANDING_THRESHOLD) {
            Ok(mut policy) => {
                // Roller mode has no standing network — command magnitude stops selecting
                // it. Nothing else reserves it: limp-fall hands back by *letting* the
                // standing network be selected, which is what stands the robot up.
                if policy_cfg.mode == Mode::Roller {
                    policy.set_standing_disabled(true);
                }
                tracing::warn!(
                    mode = policy_cfg.mode.as_str(),
                    walk = %policy_cfg.walk.display(),
                    stand = ?policy_cfg.stand.as_ref().map(|p| p.display().to_string()),
                    sitstand = ?policy_cfg.sitstand.as_ref().map(|p| p.display().to_string()),
                    ground_pick = ?policy_cfg.ground_pick.as_ref().map(|p| p.display().to_string()),
                    kicks = policy_cfg.kick_left.is_some() || policy_cfg.kick_right.is_some(),
                    roulade = ?policy_cfg.roulade.as_ref().map(|p| p.display().to_string()),
                    limp_fall,
                    "policy loaded"
                );
                Ok(Some(Controller::new(policy, tuning, skills)))
            }
            Err(e) => Err(e),
        }
    }
}

/// How many times the torque cut on the way to a power-off is tried before giving up.
const POWEROFF_TORQUE_ATTEMPTS: u32 = 3;

/// Cut torque before a power-off, and keep asking until every servo has heard.
///
/// This is the one bus write that has to land. The poweroff it precedes kills this process, so a
/// servo the cut did not reach stays stiff with nothing left running to tell it otherwise — and
/// a robot that sat down and switched off with its legs locked is exactly how a single dropped
/// ack presented, reported in the journal by the last tick that could have retried and acted on by
/// nobody. Torque writes are idempotent, so asking three times costs a few milliseconds on a tick
/// where the robot is sitting still, and it is the last thing this loop does that matters.
fn cut_torque_before_poweroff<T: RobotIo>(safety: &mut Safety<T>) {
    for attempt in 1..=POWEROFF_TORQUE_ATTEMPTS {
        match safety.set_torque(false) {
            Ok(()) => return,
            Err(e) => {
                tracing::warn!(error = %e, attempt, "cannot cut torque before power off")
            }
        }
    }
    tracing::error!(
        attempts = POWEROFF_TORQUE_ATTEMPTS,
        "torque may still be on; powering off anyway"
    );
}

/// [`try_controller`], with a failure recorded as *the* policy error.
///
/// The startup and mode-switch path: a policy that was wanted and would not load makes the robot
/// unhealthy, which is what gets a bad release rolled back rather than leaving a duck that holds
/// a pose and never walks again.
fn build_controller(
    policy_cfg: &params::ResolvedPolicy,
    limp_fall: bool,
    state: &RobotState,
) -> Option<Controller> {
    match try_controller(policy_cfg, limp_fall) {
        Ok(controller) => controller,
        Err(e) => {
            tracing::error!(error = %e, "policy unavailable; holding the pose");
            state.policy_error.store(Some(Arc::new(e.to_string())));
            None
        }
    }
}

async fn control_loop<T: RobotIo>(
    io: T,
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    params: Params,
    // Where `[policy]` is re-read from on a reload, so adding a skill needs no restart.
    params_path: PathBuf,
    period: Duration,
    poweroff: PowerOff,
) {
    // Owned rather than borrowed from `params`, because neither the mode nor the slots stay
    // what the file said: `robot.setMode` replaces the mode, `robot.loadPolicy` replaces one
    // slot, and the line below drops any override this board cannot actually load.
    let trial = params.policy.profile.is_hd1910();
    // Explicit enable is always required; configuration only controls model availability.
    if trial {
        intents.set_enabled(false);
    }
    let mut trial_previous_target = DEFAULT_POSITION;
    let mut walk_guard = trial_safety::WalkGuard::default();
    let walk_limits = hd1910_walk_limits(&params.safety.hd1910_walk);
    let recovery_limits = ground_recovery::limits(&walk_limits, false);
    let rising_limits = ground_recovery::limits(&walk_limits, true);
    let mut last_issued: Option<[f64; NUM_JOINTS]> = None;
    let mut recording_walk = false;
    let mut parking: Option<park::Park> = None;
    let mut trial_activation: Option<(Instant, [f64; NUM_JOINTS], Duration)> = None;
    let mut recovery_was_active = false;
    let mut recovery_was_policy = false;
    let mut recovery_request_id = 0;
    let mut recovery_feedback = None;
    let mut balance_drive = false;
    let mut walk_feedback = WalkFeedback::Inactive;
    let mut trial_fault: Option<String> = None;
    let mut trial_homed = false;
    let mut trial_home_samples = 0u32;
    let mut trial_tracking_report_at = Instant::now();
    let mut battery_gate = trial_safety::BatteryGate::default();
    let mut policy_params = params.policy.clone();
    // Slots running their default because an override would not load. Empty on nearly every
    // robot; anything in it makes health degraded and shows up in `robot.policies`.
    let mut slot_errors = SlotErrors::default();
    drop_unloadable_overrides(&mut policy_params, &mut slot_errors);
    // `mut` because a mode switch replaces it: the resolved policy *is* the mode, once the
    // per-mode defaults have been applied.
    let mut policy_cfg = policy_params.resolved();
    // Republished, because `RobotState::new` built both from the file and the check above may
    // have dropped an override since. A client that asks before the first tick gets what this
    // loop is actually going to load, not what the file asked for.
    state.policies.store(Arc::new(PolicyNames::of(&policy_cfg)));
    state.policy_slots.store(Arc::new(slot_report(
        &policy_params,
        &policy_cfg,
        &slot_errors,
    )));
    // Keep motor transport and IMU selection behind separate interfaces. IPC is the default and
    // does not ask the Dynamixel backend to read the legacy IMU ID; `embedded` remains available
    // for the original combined-bus hardware.
    let imu_source = match params.bus.imu.source {
        robotd_params::ImuSourceKind::Embedded => duck_control::SelectedImuSource::embedded(),
        robotd_params::ImuSourceKind::ImuDxl => duck_control::SelectedImuSource::imu_dxl(),
        robotd_params::ImuSourceKind::Unavailable => duck_control::SelectedImuSource::unavailable(),
        robotd_params::ImuSourceKind::Ipc => {
            #[cfg(target_os = "linux")]
            {
                match duck_control::IpcImuSource::bind(
                    &params.bus.imu.socket,
                    Duration::from_millis(params.bus.imu.max_age_ms),
                ) {
                    Ok(source) => duck_control::SelectedImuSource::ipc(source),
                    Err(error) => {
                        tracing::error!(%error, "cannot open IMU IPC; motion remains inhibited");
                        duck_control::SelectedImuSource::unavailable()
                    }
                }
            }
            #[cfg(not(target_os = "linux"))]
            {
                tracing::warn!(
                    "IMU IPC is available only on Linux; using the fake embedded source"
                );
                duck_control::SelectedImuSource::embedded()
            }
        }
    };
    let io = duck_control::SplitImuIo::new(io, imu_source);
    let mut safety = Safety::new(
        io,
        SafetyConfig {
            fall_gravity_z: params.safety.fall_gravity_z,
            fall_debounce: Duration::from_millis(params.safety.fall_debounce_ms),
            deadman: Duration::from_millis(params.safety.deadman_ms),
            gain_running: policy_cfg.gain,
            gain_limp: params.safety.gain_limp,
        },
    );

    let Some(mut hold) = adopt_startup_pose(&mut safety, &state, period).await else {
        return;
    };

    // Was the robot powered on already sitting? A seated duck has hips and knees folded
    // far from the standing pose. If so, the first bring-up rises via the sitstand network
    // instead of dragging the legs through the linear ramp — the ramp is for a robot that
    // is roughly standing.
    const LEG_JOINTS: [usize; 10] = [0, 1, 2, 3, 4, 10, 11, 12, 13, 14];
    let leg_deviation = LEG_JOINTS
        .iter()
        .map(|&j| (hold[j] - DEFAULT_POSITION[j]).abs())
        .sum::<f64>()
        / LEG_JOINTS.len() as f64;
    let mut seated_boot = leg_deviation > SEATED_BOOT_RAD;
    if seated_boot {
        tracing::warn!(
            deviation = format!("{leg_deviation:.2}"),
            "seated boot detected — will stand up via the sitstand policy"
        );
    }

    // Loaded once here and again on a mode switch — see `build_controller`.
    let mut controller = build_controller(&policy_cfg, params.safety.limp_fall, &state);

    tracing::warn!(
        joints = NUM_JOINTS,
        hz = 1.0 / period.as_secs_f64(),
        policy_loaded = controller.is_some(),
        driving = intents.enabled(),
        "control loop running"
    );

    let mut ticker = tokio::time::interval(period);
    // `Skip`, not `Burst` and not `Delay`.
    //
    // `Burst` replays a backlog back to back, stacking motor commands — clearly wrong. But
    // `Delay` is wrong too, and less obviously: it schedules the next tick at *now + period*
    // after each one, so every tick's wakeup latency is added to the period rather than
    // absorbed. A few milliseconds of scheduler jitter becomes a permanent rate loss.
    //
    // Measured, not reasoned about: with `Delay` this loop reported 43.1 Hz against a 50 Hz
    // target and `missed = 0` — not overrunning its work, just being rescheduled late every
    // time. With a real bus read costing 3–8 ms it would have been nearer 35 Hz, and it
    // would have looked like a hardware problem.
    //
    // `Skip` keeps the original schedule and drops missed ticks, which is what a control
    // loop wants: no backlog, no drift.
    ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

    let mut window_start = Instant::now();
    let mut window_ticks = 0u64;
    let mut last_summary = Instant::now();
    // Dropped bus reads: when one was last reported, how many have gone unreported since, and how
    // many happened in this summary window. See [`BUS_DROP_QUIET`].
    let mut last_bus_drop: Option<Instant> = None;
    let mut bus_drops_quiet = 0u32;
    let mut bus_drops_window = 0u32;
    let mut was_driving = false;
    let mut bringup = Bringup::Limp;
    // A mode switch in flight: the mode to end up in, once the robot is home. `None` the rest of
    // the time, which is nearly always.
    let mut mode_change: Option<Mode> = None;
    // A policy load in flight, for the same reason and on the same path as `mode_change`: the
    // robot goes home first, and the swap happens there.
    let mut pending_swap: Option<PendingSwap> = None;

    // Command smoothing, per the prototype: `cmd += α × (target − cmd)` at the tick rate.
    // A stick snap becomes a ramp the gait can follow; the state lives here because it is
    // per-tick, which the intent slots must not be.
    let dt = period.as_secs_f64();
    let cmd_alpha = params.control.cmd_alpha.clamp(0.0, 1.0);
    let head_alpha = params.control.head_alpha.clamp(0.0, 1.0);
    let mut twist_ema = [0.0f64; 3];
    let mut head_ema = [0.0f64; 4];
    let mut body_ema = [0.0f64; 3];

    // Coasting over a dropped bus read, and where the robot actually is.
    //
    // `known_positions` is updated from every sample that arrives and is what a fallback
    // holds. It used to be `hold`, which is only assigned when driving *stops* — and the
    // assignment needed a sample, which is the one thing a failed read does not have. So a
    // drop mid-stride held whatever `hold` was last set to, which after bring-up is the home
    // pose: one tick of "snap to standing" at full gain, mid-motion.
    let mut coast = Coast::new();
    let mut stopped_driving_at: Option<Instant> = None;

    // Contact odometry, ticked at the loop's own rate on the sample the loop already
    // read — the prototype ran it at 100 Hz on extra bus reads, which is exactly the
    // bus pressure the spasms investigation taught this loop not to add.
    let mut odometry = odometry::Odometry::alpha();

    // The sit-then-power-off sequence.
    let mut shutdown_sit: Option<Instant> = None;
    let mut powered_off = false;
    let mut warned_imu_warming = false;
    let mut maintenance_was_active = false;

    // Limp-fall (`[safety] limp_fall`): the predictor that sees a fall start, and where the
    // sequence it drives has got to. Built whether or not the mode is on — it costs a
    // multiply-subtract per tick, and having the numbers computed on every robot is what
    // makes the thresholds tunable against a recording from a robot that was not running
    // the mode.
    let mut falling = FallPredictor::new(FallPredictorConfig {
        tilt_z: params.safety.limp_fall_tilt_z,
        predicted_z: params.safety.limp_fall_predict_z,
        lookahead: Duration::from_millis(params.safety.limp_fall_lookahead_ms),
        debounce: Duration::from_millis(params.safety.limp_fall_debounce_ms),
    });
    let limp_fall_still = Duration::from_millis(params.safety.limp_fall_still_ms);
    let limp_fall_max = Duration::from_millis(params.safety.limp_fall_max_ms);
    let limp_fall_pose = Duration::from_millis(params.safety.limp_fall_pose_ms);
    let mut limp_fall = LimpFall::Idle;

    // The voice, and the ear. Both optional equipment: a robot without a codec or a bank
    // walks identically — the player degrades to a debug line, and the mic worker is only
    // spawned when configured, with its own retry loop when the audio agent reconnects.
    let mut voice = params
        .audio
        .enabled
        .then(|| sound::Sound::new(params.audio.bank.clone(), zelux_audio_client::socket_path()));
    let pet: Option<pet_detect::worker::PetHandle> = if params.audio.enabled
        && params.audio.pet_detect_resolved(params.policy.mode)
        && let Some(model) = params.audio.pet_model_resolved()
        && model.exists()
    {
        match pet_detect::worker::PetHandle::spawn(pet_detect::worker::PetConfig {
            audio_socket: zelux_audio_client::socket_path(),
            model_path: model.clone(),
            enter_threshold: params.audio.pet_enter_threshold,
            exit_threshold: params.audio.pet_exit_threshold,
        }) {
            Ok(handle) => {
                tracing::warn!(model = %model.display(), "petting detection listening");
                Some(handle)
            }
            Err(e) => {
                // Not unhealthy: the classifier is a feature, not the robot. A missing
                // model on a release that ships one is caught by the packaging tripwires.
                tracing::warn!(error = %e, "petting detection unavailable");
                None
            }
        }
    } else {
        // Configured on but nothing to run: a bench robotd, a board that predates the
        // model, or audio off. Quietly so on purpose — the mic is optional equipment.
        None
    };

    // The theremin. `[theremin] enabled` is off by default, so on most ducks this is `None`
    // and nothing here subscribes to depth at all — `tofd` keeps its own counsel, and
    // `robotctl monitor` is unaffected either way, since it subscribes to `tofd` itself.
    //
    // On a duck that has turned it on, the depth reader starts *now* and parks on `tofd`'s
    // socket whether or not anyone ever asks for an instrument: one blocked read costs
    // nothing, and connecting lazily would make the first arming window wait for a
    // connection as well as for frames — a second of silence that reads as a broken feature.
    // Also off when audio is off, since a theremin with no voice is a mouth opening for no
    // reason.
    let mut theremin = (params.theremin.enabled && params.audio.enabled)
        .then(|| theremin::Theremin::spawn(params.theremin.socket.clone(), params.theremin.hand()));
    // How far the beak is open for the chorale, slewed across ticks — see where it is written.
    let mut chorale_mouth = 0.0f64;
    // And how the head sways while singing, applied to the next tick's command.
    let mut chorale_head = [0.0f64; 4];

    // The note the theremin is holding, kept across ticks so a hand leaving the frame fades
    // the note at its own pitch instead of gliding to the bottom of the range on its way out.
    let mut theremin_hz = 0.0f64;

    // The chorale. Off unless the config opted in — see `[chorale] accept`, and note that off
    // means putting nothing on the air rather than declining politely.
    let mut chorale = (params.chorale.accept && params.audio.enabled)
        .then(|| {
            let personality = voice.as_mut().and_then(|v| v.personality())?;
            // `DUCK_CHORALE_PIECE=<id>` pins the conductor's pick — a bench lever for testing
            // one piece, read once like everything else about this process's configuration.
            let forced_piece = std::env::var("DUCK_CHORALE_PIECE")
                .ok()
                .and_then(|v| v.parse::<u8>().ok());
            Some(chorale::Chorale::new(
                personality.pitch_center_hz,
                personality.seed,
                forced_piece,
            ))
        })
        .flatten();
    if chorale.is_some() {
        tracing::warn!("chorale: this robot will sing with others");
    }

    // Say hello in this robot's own voice as the control loop comes up, as the prototype
    // does — the greet is also the audible "robotd is running" on a headless board. Its
    // own switch, because the reason to want it gone (restarting the daemon all day) is
    // not a reason to give up the triggers and the mic that `audio.enabled = false` takes
    // with it.
    if let Some(voice) = voice.as_mut()
        && params.audio.greet
    {
        voice.play("greet", false);
    }

    // When the joints in `sensors` were actually read, `CLOCK_MONOTONIC` ns — the clock
    // `tof.frame` and a mapper share. Stamped at the read, not at publish, because
    // `controller.step()` (an ONNX forward pass) sits between the two and would bias every
    // `robot.state` timestamp by one inference otherwise. It rides the coast: a coasted tick
    // republishes the last fresh sample, so it must republish that sample's read time too.
    let mut sensors_read_ns = 0u64;
    while !state.shutdown.load(Ordering::Relaxed) {
        ticker.tick().await;
        let tick_start = Instant::now();

        let read_at = proto::clock::monotonic_ns();
        let fresh = match safety.read() {
            Ok(sensors) if !trial || trial_safety::observation_valid(&sensors) => {
                state.consecutive_errors.store(0, Ordering::Relaxed);
                state.last_servo_sample_us.store(
                    state.started.elapsed().as_micros() as u64 + 1,
                    Ordering::Release,
                );
                sensors_read_ns = read_at;
                Some(sensors)
            }
            Ok(_) => {
                state.consecutive_errors.fetch_add(1, Ordering::Relaxed);
                tracing::error!("trial invalid observation; explicit re-enable required");
                intents.set_enabled(false);
                trial_fault = Some("invalid observation".into());
                None
            }
            Err(e) => {
                let n = state.consecutive_errors.fetch_add(1, Ordering::Relaxed) + 1;
                bus_drops_window += 1;

                // A run of them is a fault, and stays as loud as it was: every tenth, at once.
                // An isolated drop is ordinary, and `consecutive` resets on the next good read —
                // so `n == 1` was true of every drop on a bus that recovers each time, and
                // logging on it filled the journal. One line per [`BUS_DROP_QUIET`], saying how
                // many it stands for.
                let a_run = n.is_multiple_of(10);
                let due = last_bus_drop.is_none_or(|at| at.elapsed() >= BUS_DROP_QUIET);
                if a_run || due {
                    tracing::warn!(
                        error = %e,
                        consecutive = n,
                        // Zero on a run, and on the first drop after a quiet spell. Non-zero is
                        // the rate: that many more happened and were not worth their own lines.
                        also = bus_drops_quiet,
                        "bus read failed"
                    );
                    last_bus_drop = Some(Instant::now());
                    bus_drops_quiet = 0;
                } else {
                    bus_drops_quiet += 1;
                }
                None
            }
        };

        // Coast over a dropped read on the last good sample — see [`COAST_TICKS`]. The
        // distinction between "fresh" and "what the policy steps from" matters twice below:
        // safety only observes fresh samples, so a repeat cannot feed the fall debounce, and
        // `known_positions` only advances on fresh ones, so a coasted tick cannot pretend to
        // know where the joints have moved to.
        let maintenance_at_tick_start = state.servo_session_active.load(Ordering::Acquire);
        if maintenance_at_tick_start || intents.enabled() {
            state
                .protocol_restart_relaxed
                .store(false, Ordering::Release);
        }
        if trial && maintenance_at_tick_start {
            trial_homed = false;
            trial_home_samples = 0;
            intents.set_enabled(false);
        }
        // All profiles share the bounded coast window. Exhausting it pauses driving;
        // it does not revoke the user's enable request. Fresh feedback resumes control.
        let sensors = coast.sample(fresh);

        // Drain one-shot robot actions while Studio owns the bus, but do not let queued power,
        // reboot, shutdown, mode or policy requests take effect behind the maintenance UI.
        if maintenance_at_tick_start {
            let _ = intents.take_power_request();
            let _ = intents.take_reboot_motors();
            let _ = intents.take_skills();
            let _ = intents.take_sounds();
            let _ = intents.take_theremin_request();
            let _ = intents.take_chorale_request();
            let _ = intents.take_chorale_heard();
            let _ = intents.take_mode_switch();
            let _ = intents.take_policy_change();
            let _ = intents.take_shutdown();
            intents.set_twist([0.0; 3]);
            intents.set_head([0.0; 4]);
            intents.set_pose(intents::PoseIntent {
                body: [0.0; 3],
                active: false,
            });
            intents.set_mouth(0.0);
        }

        if let Some(fresh) = fresh.as_ref() {
            safety.observe(fresh, period);
            // Only once the orientation filter has converged: seeding the anchor from a
            // quaternion that is still swinging would put the world origin somewhere the
            // robot never was. A coasted tick is skipped too — repeating a stale sample
            // into the estimator would tell it the robot froze, which it did not.
            if safety.imu_ready() {
                odometry.update(&fresh.positions, fresh.imu.quat);
            }
        }
        state.fallen.store(safety.fallen(), Ordering::Relaxed);

        let mut snapshot = intents.snapshot();
        let imu_current = safety.imu_ready() && safety.imu_stale().run == 0;
        let was_waiting_for_imu = matches!(walk_feedback, WalkFeedback::Waiting { .. });
        let feedback_at = Instant::now();
        let feedback_step = walk_feedback.check(
            feedback_at,
            snapshot.enabled && !maintenance_at_tick_start,
            imu_current,
            fresh.as_ref(),
            safety.fallen(),
            params
                .safety
                .limp_fall_tilt_z
                .min(params.safety.fall_gravity_z),
        );
        if !snapshot.enabled
            || !feedback_step.preserves_drive(was_driving)
            || maintenance_at_tick_start
        {
            balance_drive = false;
        }
        gate_walk_feedback(feedback_step, &intents, &mut snapshot, &mut twist_ema);
        if let FeedbackStep::Stop(reason) = feedback_step {
            balance_drive = false;
            trial_homed = false;
            trial_fault = Some(reason.into());
            tracing::warn!(reason, "walking stopped after IMU interruption");
        }
        if trial && snapshot.enabled {
            if !bringup.ready_to_drive(trial_homed, balance_drive) {
                intents.set_enabled(false);
                snapshot.enabled = false;
                trial_fault = Some("initialize to home before enabling".into());
            } else {
                trial_fault = None;
            }
        }
        let (gated, deadman) = safety.gate(snapshot.command, snapshot.twist_age);
        let mut limits: Vec<duck_control::safety::Limit> = deadman.into_iter().collect();

        // An explicit `robot.init` / `robot.relax`, taken once.
        //
        // Before the enable-driven bring-up below, so a `relax` that arrives in the same tick as a
        // still-set `enabled` flag wins — `request_relax` clears that flag, and reading the request
        // first means the order cannot invert.
        match intents.take_power_request() {
            Some(intents::PowerRequest::Init)
                if state.leg_mapping_pending.load(Ordering::Acquire) =>
            {
                intents.set_enabled(false);
                snapshot.enabled = false;
                tracing::warn!(
                    "initialization ignored until saved leg ID mapping is applied by restart"
                );
            }
            // The power-off has been asked for and torque is off. Standing the robot up now would
            // hand the poweroff a robot mid-ramp, stiff, which is the outcome the sit exists to
            // avoid.
            Some(intents::PowerRequest::Init) if powered_off => {
                tracing::warn!("robot.init ignored: the robot is powering off")
            }
            Some(intents::PowerRequest::Init)
                if trial && (fresh.is_none() || !safety.imu_ready()) =>
            {
                trial_fault = Some("initialization requires fresh feedback and a ready IMU".into());
            }
            Some(intents::PowerRequest::Init) => {
                state
                    .protocol_restart_relaxed
                    .store(false, Ordering::Release);
                if let Some(controller) = controller.as_mut() {
                    controller.reset_for_home();
                }
                if trial {
                    intents.set_enabled(false);
                    snapshot.enabled = false;
                    trial_homed = false;
                    trial_home_samples = 0;
                    trial_fault = None;
                }
                match (bringup, sensors.as_ref()) {
                    // Unlike `enable`, this needs no policy: "stand up" is a reasonable thing to ask of
                    // a robot with no walking network at all, and it is what a bench robot needs before
                    // anything else can be tested.
                    (Bringup::Limp, Some(sensors)) => match safety.set_torque(true) {
                        Ok(()) => {
                            if !trial
                                && seated_boot
                                && controller.as_ref().is_some_and(|c| c.has_sitstand())
                            {
                                seated_boot = false;
                                tracing::warn!(
                                    "robot.init: seated boot — rising via the sitstand policy"
                                );
                                controller
                                    .as_mut()
                                    .expect("checked above")
                                    .begin_boot_rise();
                                bringup = Bringup::Ready;
                            } else {
                                tracing::warn!(
                                    ?HOME_RAMP,
                                    "robot.init: torque on, ramping to home"
                                );
                                bringup = Bringup::Homing {
                                    from: sensors.positions,
                                    since: tick_start,
                                };
                            }
                        }
                        Err(e) => {
                            if trial {
                                trial_fault = Some(format!(
                                    "initialization failed; torque state must be checked: {e}"
                                ));
                                intents.set_enabled(false);
                                state.homed.store(false, Ordering::Relaxed);
                            }
                            tracing::warn!(error = %e, "cannot enable torque");
                        }
                    },
                    // Already up: ramp back to home from wherever the joints are, as the
                    // prototype's init_position always does — Start on a robot stopped
                    // mid-crouch must not hand the policy that crouch as its starting pose.
                    // The policy holds off while Homing runs and resumes at Ready.
                    (Bringup::Ready, Some(sensors)) => {
                        tracing::warn!(?HOME_RAMP, "robot.init: re-homing from the current pose");
                        bringup = Bringup::Homing {
                            from: sensors.positions,
                            since: tick_start,
                        };
                    }
                    // Mid-ramp, or no sample to ramp from: nothing to do, and saying so beats
                    // a silent no-op.
                    (state, _) => tracing::info!(?state, "robot.init: nothing to bring up"),
                }
            }
            Some(intents::PowerRequest::Relax) => match safety.set_torque(false) {
                Ok(()) => {
                    state
                        .protocol_restart_relaxed
                        .store(true, Ordering::Release);
                    tracing::warn!("robot.relax: torque off");
                    // Back to the start, so the next `init` or Start ramps from wherever the robot
                    // ends up rather than assuming it is still at the home pose.
                    bringup = Bringup::Limp;
                    was_driving = false;
                    if trial {
                        trial_homed = false;
                        trial_home_samples = 0;
                        state.homed.store(false, Ordering::Relaxed);
                        trial_fault = None;
                    }
                }
                Err(e) => {
                    if trial {
                        trial_homed = false;
                        state.homed.store(false, Ordering::Relaxed);
                        intents.set_enabled(false);
                        trial_fault = Some(format!("relax failed; torque state unconfirmed: {e}"));
                    }
                    state
                        .protocol_restart_relaxed
                        .store(false, Ordering::Release);
                    tracing::warn!(error = %e, "cannot cut torque; the robot is still powered")
                }
            },
            None => {}
        }

        // `robot.rebootMotors`: torque off everywhere, then REBOOT the named servos (every servo
        // when none are named). The rebooted servos are off the bus for a few hundred milliseconds
        // — the reads fail and the loop coasts through it — and come back with torque off and
        // EEPROM gains; the forgotten gain cache makes the next write restore the gains, and the
        // robot is back at limp, so the next `init` or Start brings it up like a fresh boot. Torque
        // off first on purpose: a tripped servo is usually a leg, and a robot standing on the other
        // leg while one reboots is not a robot to leave standing.
        if let Some(ids) = intents.take_reboot_motors() {
            let ids: Vec<u8> = if ids.is_empty() {
                duck_control::model::JOINT_IDS.to_vec()
            } else {
                ids
            };
            if let Err(e) = safety.set_torque(false) {
                tracing::warn!(error = %e, "robot.rebootMotors: torque off failed on a servo; rebooting anyway");
            }
            match safety.reboot_motors(&ids) {
                Ok(()) => tracing::warn!(
                    ?ids,
                    "robot.rebootMotors: rebooted; init or Start brings the robot up"
                ),
                Err(e) => tracing::warn!(error = %e, ?ids, "robot.rebootMotors: failed part-way"),
            }
            bringup = Bringup::Limp;
            was_driving = false;
        }

        // One-shot skill requests, taken once per tick like the power request. They need a
        // driving robot — the prototype's buttons likewise did nothing until the policy ran.
        let skills_ready = snapshot.enabled
            && bringup.ready_to_drive(!trial || trial_homed, balance_drive)
            && (!trial || (fresh.is_some() && imu_current))
            && !maintenance_at_tick_start
            && shutdown_sit.is_none()
            && controller.is_some();
        state.skills_ready.store(skills_ready, Ordering::Release);
        let requests = intents.take_skills();
        if requests.any() {
            match controller.as_mut() {
                Some(controller) if skills_ready => {
                    let outcome = |what: &str, result: Result<(), &'static str>| match result {
                        Ok(()) => tracing::warn!(skill = what, "skill started"),
                        Err(reason) => tracing::warn!(skill = what, reason, "skill refused"),
                    };
                    if requests.ground_pick {
                        outcome("ground_pick", controller.start_ground_pick());
                    }
                    if requests.sit_toggle {
                        match controller.sit_toggle() {
                            Ok(direction) => tracing::warn!(direction, "sit toggle"),
                            Err(reason) => tracing::warn!(reason, "sit toggle refused"),
                        }
                    }
                    // The configurable one-shots, in priority order. A held button lands here
                    // every tick, so only the *start* of one is journal-worthy: `Ok(false)` is a
                    // chain refresh and stays quiet.
                    for index in requests.requested() {
                        let name = controller
                            .skill_names()
                            .get(index)
                            .cloned()
                            .unwrap_or_else(|| index.to_string());
                        match controller.start_skill(index) {
                            Ok(true) => tracing::warn!(skill = %name, "skill started"),
                            Ok(false) => {}
                            Err(reason) => {
                                tracing::debug!(skill = %name, reason, "skill refused");
                            }
                        }
                    }
                }
                _ => tracing::info!("skill request ignored: the policy is not driving"),
            }
        }

        // A Studio maintenance lease owns all actuator intent while it is active. Drain
        // one-shots even if they were queued just before the lease began; force continuous
        // levels to neutral so a stale head/mouth command cannot reappear after release.
        let maintenance_before_intents = state.servo_session_active.load(Ordering::Acquire);
        if maintenance_before_intents {
            let _ = intents.take_skills();
            let _ = intents.take_sounds();
            let _ = intents.take_theremin_request();
            let _ = intents.take_chorale_request();
            let _ = intents.take_chorale_heard();
            let _ = intents.take_shutdown();
            let _ = intents.take_mode_switch();
            let _ = intents.take_policy_change();
            intents.set_twist([0.0; 3]);
            intents.set_head([0.0; 4]);
            intents.set_pose(intents::PoseIntent {
                body: [0.0; 3],
                active: false,
            });
            intents.set_mouth(0.0);
            intents.request_theremin(false);
            intents.request_chorale(false, None);
        }

        // Sounds: the wheee hold as a level, then the one-shot tags queued by clients. In
        // that order, because the ride owns the PCM while it lasts — the one-shots have to
        // see the ride this tick started (they wait) or the release this tick did (they
        // play). The hold is held only while `padd`'s re-notifications stay fresh; a client
        // that dies mid-ride leaves a ride that lands rather than one that loops forever.
        if let Some(voice) = voice.as_mut() {
            let hold = if powered_off {
                intents::WheeeHold::Released
            } else {
                intents.wheee_hold()
            };
            voice.theremin_settle();
            voice.wheee(hold);
            for tag in intents.take_sounds() {
                voice.play(tag.as_str(), false);
            }

            // Petting: coo, exactly when the prototype coos — not fallen, no scripted move
            // in flight. The verdict is used bare here (not the armed fall gate): this is a
            // sound cue, and cooing while face-down would be worse than staying quiet.
            if let Some(pet) = pet.as_ref() {
                while let Some(ev) = pet.try_recv_event() {
                    match ev {
                        pet_detect::PettingEvent::Start => {
                            let calm =
                                !safety.fallen() && controller.as_ref().is_none_or(|c| !c.busy());
                            if calm {
                                tracing::info!("petting started");
                                voice.play("coo", false);
                            } else {
                                tracing::debug!("petting detected (ignored: busy or down)");
                            }
                        }
                        pet_detect::PettingEvent::End => tracing::debug!("petting ended"),
                    }
                }
                // Ambient sound events have no consumer until the autonomous brain arrives;
                // surfaced at debug so mic tuning on a bench has data to look at.
                while let Some(ev) = pet.try_recv_sound() {
                    tracing::debug!(event = ?ev, "ambient sound");
                }
            }
        }

        // A drive-mode switch: `robot.setMode`, which the pad's held D-pad up sends.
        //
        // The robot goes back to its home pose first and the policies load there, for the reason
        // the prototype relaunched into pose 0: swapping the network under a moving gait means the
        // next tick is a different policy's idea of what the legs were doing. Torque stays on
        // throughout — the robot holds itself up across the swap rather than sitting down.
        if let Some(code) = intents.take_mode_switch() {
            let target = mode_of(code);
            if target == policy_params.mode {
                tracing::info!(
                    mode = target.as_str(),
                    "already in that mode; nothing to switch"
                );
            } else if mode_change.is_some() {
                tracing::warn!(mode = target.as_str(), "a mode switch is already in flight");
            } else {
                tracing::warn!(
                    from = policy_params.mode.as_str(),
                    to = target.as_str(),
                    "mode switch: going home before loading the other policies"
                );
                // The prototype's cue, and worth keeping: one quack for walking, two for roller,
                // so the robot says which mode it is going to without anybody reading a log.
                if let Some(voice) = voice.as_mut() {
                    voice.play("chirp", false);
                    if target == Mode::Roller {
                        voice.play("chirp", false);
                    }
                }
                mode_change = Some(target);
                // Home the robot with the machinery `init` and a fall recovery already use: it
                // ramps per tick, and `driving` is false until it reaches Ready.
                if let Some(sensors) = sensors.as_ref() {
                    bringup = Bringup::Homing {
                        from: sensors.positions,
                        since: tick_start,
                    };
                }
            }
        }

        // A policy change: `robot.loadPolicy`. The networks load on their own thread, and where
        // the swap then happens depends on what is driving — see `change_disturbs`.
        //
        // A change to the network that has the robot takes the mode switch's path and for the
        // same reason: swapping a network under a moving gait means the next tick is a different
        // policy's idea of what the legs were doing. So the robot goes home first and the swap
        // happens there, torque on throughout. A change to any other network is swapped in
        // wherever the robot is, carrying the running state across, so a `walk` reset under a
        // seated robot is a config change and not a stand-up.
        if let Some(change) = intents.take_policy_change() {
            if mode_change.is_some() || pending_swap.is_some() {
                tracing::warn!("a policy change is already in flight; ignoring this one");
            } else if let Some(candidate) =
                candidate_params(&change, &policy_params, &params_path, &mut slot_errors)
            {
                let cfg = candidate.resolved();
                // Only a network that stepped last tick counts as driving: a robot that is
                // disabled, limp or mid-ramp has nothing running that a swap could interrupt.
                let driving = if was_driving {
                    controller.as_ref().and_then(|c| c.driving())
                } else {
                    None
                };
                let disturbs = change_disturbs(driving.as_ref(), &change, &policy_cfg, &cfg);
                let (tx, rx) = std::sync::mpsc::sync_channel(1);
                let load_cfg = cfg.clone();
                let limp_fall = params.safety.limp_fall;
                let spawned = std::thread::Builder::new()
                    .name("policy-load".to_owned())
                    .spawn(move || {
                        // A receiver that has gone away is a loop that has stopped; nothing
                        // to do with the result then.
                        let _ = tx
                            .send(try_controller(&load_cfg, limp_fall).map_err(|e| e.to_string()));
                    });
                match spawned {
                    Err(e) => tracing::error!(
                        change = describe_change(&change),
                        error = %e,
                        "cannot start loading the policy; keeping what is running"
                    ),
                    Ok(_) => {
                        if disturbs {
                            tracing::warn!(
                                change = describe_change(&change),
                                driving = %driving.as_ref().map_or_else(String::new, |d| d.to_string()),
                                "policy change replaces the network driving: going home before swapping"
                            );
                            // Home first only when the robot is actually up. The ramp exists to
                            // stop a network being swapped under a moving gait, and a robot
                            // lying limp on a bench has no gait to protect — while standing one
                            // up because somebody loaded a file would be a surprise of its own,
                            // and on a table a nasty one. So the swap below waits for the ramp
                            // when there is one and happens as soon as the load lands when
                            // there is not.
                            if bringup == Bringup::Ready
                                && let Some(sensors) = sensors.as_ref()
                            {
                                bringup = Bringup::Homing {
                                    from: sensors.positions,
                                    since: tick_start,
                                };
                            }
                        } else {
                            tracing::warn!(
                                change = describe_change(&change),
                                driving = %driving.as_ref().map_or_else(|| "nothing".to_owned(), |d| d.to_string()),
                                "policy change leaves the network driving alone: swapping in place"
                            );
                        }
                        pending_swap = Some(PendingSwap {
                            change,
                            candidate,
                            cfg,
                            disturbs,
                            loading: rx,
                            built: None,
                        });
                    }
                }
            }
        }
        if let Some(pending) = pending_swap.as_mut() {
            pending.poll();
        }

        // The sit-then-power-off sequence: `robot.shutdown`, or a genuinely empty pack.
        // The battery reading is a ~10 s EMA refreshed once a second, so a load sag cannot
        // reach the floor — a pack that gets there is spent.
        let battery_v = f64::from_bits(state.battery_v.load(Ordering::Relaxed));
        let confirmed_trial_low = battery_gate.update(
            state.started.elapsed(),
            state.battery_sample_us.load(Ordering::Relaxed),
            f64::from_bits(state.battery_raw_v.load(Ordering::Relaxed)),
            battery_v,
        );
        let battery_empty = params.safety.battery_empty_shutdown
            && battery_v > 0.0
            && battery_v <= duck_control::model::BATTERY_EMPTY_V
            && (!trial || confirmed_trial_low);
        if !powered_off && shutdown_sit.is_none() && (intents.take_shutdown() || battery_empty) {
            let can_sit = snapshot.enabled
                && bringup == Bringup::Ready
                && !safety.fallen()
                && controller.as_ref().is_some_and(|c| c.has_sitstand());
            if can_sit {
                tracing::warn!(battery_empty, "shutdown: sitting down before power off");
                // Goodbye peck; non-blocking — it plays out during the sit.
                if let Some(voice) = voice.as_mut() {
                    voice.play("peck", false);
                }
                controller
                    .as_mut()
                    .expect("can_sit checked the controller")
                    .begin_shutdown_sit();
                shutdown_sit = Some(tick_start);
            } else {
                tracing::warn!(
                    battery_empty,
                    battery_v,
                    raw_v = f64::from_bits(state.battery_raw_v.load(Ordering::Relaxed)),
                    sample_us = state.battery_sample_us.load(Ordering::Relaxed),
                    "shutdown: cutting torque and powering off"
                );
                cut_torque_before_poweroff(&mut safety);
                // Goodbye peck; blocking, so it is heard before the poweroff kills this
                // process's cgroup. The one deliberate block in the loop, on its last tick.
                if let Some(voice) = voice.as_mut() {
                    voice.play("peck", true);
                }
                intents.set_enabled(false);
                bringup = Bringup::Limp;
                powered_off = true;
                poweroff();
            }
        }
        let shutdown_sit_hold = controller.as_ref().map_or(SHUTDOWN_SIT, |c| {
            Duration::from_secs_f64(c.shutdown_sit_secs())
        });
        if let Some(started) = shutdown_sit
            && !powered_off
            && tick_start.duration_since(started) >= shutdown_sit_hold
        {
            tracing::warn!("sit complete: cutting torque and powering off");
            cut_torque_before_poweroff(&mut safety);
            intents.set_enabled(false);
            bringup = Bringup::Limp;
            powered_off = true;
            poweroff();
        }

        // Limp-fall (`[safety] limp_fall`): catch the fall on the way down.
        //
        // The standing policy is a good stand-up-er and a bad faller. It stands a still
        // robot up cleanly from face-down or face-up; asked to do it out of a dynamic fall
        // it tries, fails, tries again — at walking gain, against the floor — and the
        // motors pay for every attempt. So take the fall away from it: go soft before the
        // landing, let the robot arrive limp, put it back into the standing pose, and only
        // then hand it over. What the policy then sees is the case it is good at.
        //
        // Everything here is off the policy's path by construction: `driving` is false for
        // the whole sequence, so the controller is not stepped and the targets below come
        // from this block. Nothing in `safety` needs telling: the fall verdict gates
        // nothing, so the pose ramp moves a robot lying on the floor like any other tick.
        if params.safety.limp_fall {
            // Abandoned mid-sequence: someone cut the torque, disabled the policy, or the
            // shutdown sit started. Whatever took over owns the robot now — drop out rather
            // than finishing a pose ramp nobody asked for, and hold where the robot is
            // rather than snapping back to a pose it collapsed out of a second ago.
            if limp_fall != LimpFall::Idle
                && !(snapshot.enabled
                    && bringup == Bringup::Ready
                    && shutdown_sit.is_none()
                    && !powered_off)
            {
                tracing::warn!("limp-fall abandoned — something else took the robot");
                limp_fall = LimpFall::Idle;
                falling.reset();
                hold = coast.known_positions(hold);
            }
            match limp_fall {
                LimpFall::Idle => {
                    // Only on a fresh sample: a coasted one is the same reading twice, and
                    // feeding it to a debounce would let one bad tick count three times.
                    let eligible = was_driving
                        // Already down. There is no fall left to catch, and this is what
                        // stops the sequence firing at a robot on the floor working its way
                        // upright: a stand-up rocks, and a rock is a tilt with a rate on it.
                        // Limping through that would be an endless limp-pose-retry loop.
                        && !safety.fallen()
                        && shutdown_sit.is_none()
                        && !powered_off
                        // A roulade tips the robot over on purpose, a ground pick pitches it
                        // forward, and a sit is not a fall. Limping through any of them would
                        // break a move that was working.
                        && controller
                            .as_ref()
                            .is_some_and(|c| !c.busy() && !c.is_sitting());
                    match fresh.as_ref() {
                        Some(fresh) if eligible && safety.imu_ready() => {
                            if falling.observe(&fresh.imu, period) {
                                tracing::warn!(
                                    gravity_z = format!("{:.2}", fresh.imu.gravity[2]),
                                    rate =
                                        format!("{:.2}", FallPredictor::gravity_z_rate(&fresh.imu)),
                                    gain = params.safety.gain_limp,
                                    "falling — going limp to land soft"
                                );
                                limp_fall = LimpFall::Limp {
                                    since: tick_start,
                                    landing: Landing::default(),
                                };
                            }
                        }
                        // Not eligible, or blind for this tick. Drop any debounce in
                        // progress rather than resuming it later against a robot that has
                        // moved on.
                        _ => falling.reset(),
                    }
                }
                LimpFall::Limp { since, mut landing } => {
                    let rate = fresh
                        .as_ref()
                        .map(|s| s.imu.gyro.iter().map(|w| w * w).sum::<f64>().sqrt());
                    let landed = landing.observe(
                        rate,
                        period,
                        params.safety.limp_fall_still_rate,
                        limp_fall_still,
                    );
                    // Whatever the gyro says: a robot held in someone's hands, or resting
                    // against something that keeps nudging it, must not stay limp forever.
                    let timed_out = tick_start.duration_since(since) >= limp_fall_max;
                    if landed || timed_out {
                        // From where the robot actually is. `hold` is where it was when
                        // driving stopped, which is a pose it has since collapsed out of —
                        // ramping from that would start with a jump.
                        let from = coast.known_positions(hold);
                        tracing::warn!(
                            limp_ms = tick_start.duration_since(since).as_millis(),
                            timed_out,
                            pose_ms = limp_fall_pose.as_millis(),
                            "landed — posing back to standing"
                        );
                        limp_fall = LimpFall::Posing {
                            from,
                            since: tick_start,
                        };
                    } else {
                        limp_fall = LimpFall::Limp { since, landing };
                    }
                }
                LimpFall::Posing { since, .. } => {
                    if tick_start.duration_since(since) >= limp_fall_pose {
                        tracing::warn!("posed — handing back to the standing policy");
                        limp_fall = LimpFall::Idle;
                        falling.reset();
                        hold = DEFAULT_POSITION;
                        // Hand back to the policy, and let it choose. The twist has been
                        // held at zero through the whole sequence, so with nobody driving
                        // the standing network is what command magnitude selects — which
                        // is the stand-up. A client that *is* driving gets its walk back;
                        // the humans stay in charge, here as everywhere else.
                        if let Some(controller) = controller.as_mut() {
                            controller.reset();
                        }
                    }
                }
            }
        }
        let in_limp_fall = limp_fall != LimpFall::Idle;

        // Smooth the command. The limp-fall sequence holds the twist at zero outright, so
        // the robot is not handed back mid-command; and leaving body-pose mode snaps the
        // body back to nominal rather than gliding, which is its B-button exit.
        let twist_target = if in_limp_fall { [0.0; 3] } else { gated.twist };
        if in_limp_fall {
            twist_ema = [0.0; 3];
        }
        if trial {
            control::smooth_trial_twist(&mut twist_ema, twist_target, cmd_alpha, snapshot.enabled);
        } else {
            for (ema, target) in twist_ema.iter_mut().zip(twist_target) {
                slew(ema, target, cmd_alpha);
            }
        }
        for (ema, target) in head_ema.iter_mut().zip(gated.head) {
            slew(ema, target, head_alpha);
        }
        if snapshot.pose.active {
            for (ema, target) in body_ema.iter_mut().zip(snapshot.pose.body) {
                slew(ema, target, cmd_alpha);
            }
        } else {
            body_ema = [0.0; 3];
        }
        let command = PolicyCommand {
            twist: twist_ema,
            // The chorale's sway rides on top of whatever the head was asked to do, computed
            // last tick (20 ms stale, invisible at sway speed) and slewed to zero when the
            // singing stops so the head settles rather than snaps.
            head: [
                head_ema[0] + chorale_head[0],
                head_ema[1] + chorale_head[1],
                head_ema[2] + chorale_head[2],
                head_ema[3] + chorale_head[3],
            ],
            body: BodyPose {
                z: body_ema[0],
                roll: body_ema[1],
                pitch: body_ema[2],
            },
        };

        let mut command = if policy_cfg.profile.is_hd1910() {
            control::hd1910_trial_command(command)
        } else {
            command
        };

        // Bring the robot up when someone asks it to drive and it has no torque yet.
        //
        // Not gated on the fall: a fallen robot ramps like any other, as the prototype
        // does. Being down is a report, and the humans stay in charge.
        //
        // Needs a sample: `from` is where the joints actually are, and starting a ramp from a
        // position nobody read would be the lurch this exists to avoid.
        // `controller.is_some()` as well, because this call means "enable the policy": powering the
        // joints to run a policy that is disabled or would not load is work towards nothing, and it
        // would make a release whose bundle is broken stand the robot up and then hold. A robot that
        // should stand without a policy is what `robotd init` is for.
        //
        // And never once the power-off has begun. `snapshot.enabled` was read at the top of this
        // tick, and the sit-complete path above clears the flag *and* sets `Limp` in the middle
        // of it — so without the guard, the very tick that cut torque for the poweroff turned it
        // back on and started ramping the robot to home. Seen on the robot as "sits, stands back
        // up, switches off", or when the poweroff was quicker, "sits, switches off, stiff".
        if !powered_off
            && let (Bringup::Limp, true, true, Some(sensors)) = (
                bringup,
                snapshot.enabled,
                controller.is_some(),
                sensors.as_ref(),
            )
        {
            match safety.set_torque(true) {
                Ok(()) => {
                    if !trial
                        && seated_boot
                        && controller.as_ref().is_some_and(|c| c.has_sitstand())
                    {
                        // Seated boot: hold the seat and rise via the sitstand network —
                        // the linear ramp would drag folded legs sideways through the floor.
                        seated_boot = false;
                        tracing::warn!("seated boot — rising via the sitstand policy");
                        controller
                            .as_mut()
                            .expect("checked above")
                            .begin_boot_rise();
                        bringup = Bringup::Ready;
                    } else {
                        tracing::warn!(
                            ?HOME_RAMP,
                            "enabling the policy: torque on, ramping to home"
                        );
                        bringup = Bringup::Homing {
                            from: sensors.positions,
                            since: tick_start,
                        };
                    }
                }
                // Reported, not fatal, and it stays `Limp` so the next tick tries again: a bus that
                // dropped one transaction is ordinary, and a robot that refused to ever come up
                // because of it would be worse than one that keeps asking.
                Err(e) => tracing::warn!(error = %e, "cannot enable torque; the robot stays limp"),
            }
        }

        if trial
            && let Bringup::Homing { since, .. } = bringup
            && tick_start.duration_since(since) >= HOME_RAMP
        {
            if fresh.as_ref().is_some_and(trial_safety::home_measured) && safety.imu_ready() {
                trial_home_samples += 1;
            } else {
                trial_home_samples = 0;
            }
            if tick_start.duration_since(since) > Duration::from_secs(8) && trial_home_samples < 3 {
                hold = coast.known_positions(hold);
                bringup = Bringup::Limp;
                trial_homed = false;
                // The confirmation window is over. Do not keep the joints energized in an
                // unconfirmed pose, and do not leave the prior hold target pulling them away
                // from home. The power request is handled by the control loop next tick.
                intents.request_relax();
                trial_fault =
                    Some("home feedback confirmation timed out; re-initialize required".into());
            }
        }
        // The ramp finishing is what makes the policy eligible to drive.
        //
        // Unless the robot went home for a swap whose networks are still loading. Then it holds
        // here, at the pose the ramp reached, until they land: the ramp exists so the swap happens
        // at rest, and going `Ready` with the old controller for the second the load still needs
        // would hand it the robot for exactly that second.
        if let Bringup::Homing { .. } = bringup
            && bringup.homing_target(tick_start).is_none()
            && pending_swap
                .as_ref()
                .is_some_and(|p| p.disturbs && !p.ready())
        {
            hold = DEFAULT_POSITION;
        } else if let Bringup::Homing { .. } = bringup
            && bringup.homing_target(tick_start).is_none()
            && (!trial || trial_home_samples >= 3)
        {
            // Home, and a switch waiting: load the other mode's bundle here, where the robot is
            // standing still at a known pose with torque on. `Policy::load` validates and warms
            // up each network, so this blocks the loop for a moment — deliberately, and in the one
            // place where a stalled command stream costs nothing, because the robot is holding a
            // pose rather than mid-stride. Missed ticks in that window are expected.
            if let Some(target) = mode_change.take() {
                policy_params.mode = target;
                let cfg = policy_params.resolved();
                state.policy_error.store(None);
                controller = build_controller(&cfg, params.safety.limp_fall, &state);
                // Published together with the mode, and only after the load: a client that reads
                // `robot.mode` and gets the new one must not then be told the old mode's networks.
                state.policies.store(Arc::new(PolicyNames::of(&cfg)));
                state.mode.store(mode_code(target), Ordering::Relaxed);
                state
                    .policy_slots
                    .store(Arc::new(slot_report(&policy_params, &cfg, &slot_errors)));
                policy_cfg = cfg;
                tracing::warn!(
                    mode = target.as_str(),
                    loaded = controller.is_some(),
                    "mode switch complete"
                );
            }

            tracing::warn!(
                policy_enabled = intents.enabled(),
                "home reached; policy requires explicit enable"
            );
            bringup = Bringup::Ready;
            if trial {
                trial_homed = true;
            }
            hold = DEFAULT_POSITION;
        }
        // A loaded policy change, applied where it is safe to: at the home pose the ramp above
        // just reached when the change replaces the network driving, or wherever the robot is
        // when it does not. Never mid-ramp, which is the one state where the joints are moving
        // somewhere they have not arrived.
        //
        // What differs from a mode switch is the failure. A mode switch that will not load
        // leaves the robot unhealthy, because the release it shipped in is broken. A load is
        // somebody *trying* a file, and losing the gait you had over it would be a worse answer
        // than the file being refused — so nothing is swapped unless the new controller built.
        if !matches!(bringup, Bringup::Homing { .. })
            && let Some(swap) = pending_swap.take_if(|p| p.ready())
        {
            let PendingSwap {
                change,
                candidate,
                cfg,
                disturbs,
                built,
                ..
            } = swap;
            match built.expect("take_if checked the load has finished") {
                Ok(mut built) => {
                    // The network driving is unchanged, so the robot need not notice: the
                    // new controller takes over the old one's seat, skill and filter state
                    // and the next tick is the same network from the same place.
                    if !disturbs
                        && let (Some(new), Some(old)) = (built.as_mut(), controller.as_ref())
                    {
                        new.carry_over(old);
                    }
                    controller = built;
                    policy_params = candidate;
                    // Whatever this slot could not do before, it is not doing it now: either
                    // it loaded, or it went back to a default that is known to.
                    match &change {
                        intents::PolicyChange::Slot { slot, .. } => slot_errors.clear(*slot),
                        // A reload re-reads every file, so every slot's verdict is fresh again.
                        intents::PolicyChange::ResetAll | intents::PolicyChange::Reload => {
                            slot_errors = SlotErrors::default()
                        }
                    }
                    state.policy_error.store(None);
                    state.policy_change_error.store(None);
                    state.policies.store(Arc::new(PolicyNames::of(&cfg)));
                    state.policy_slots.store(Arc::new(slot_report(
                        &policy_params,
                        &cfg,
                        &slot_errors,
                    )));
                    policy_cfg = cfg;
                    tracing::warn!(
                        change = describe_change(&change),
                        loaded = controller.is_some(),
                        in_place = !disturbs,
                        "policy change complete"
                    );
                }
                Err(e) => {
                    // `candidate` is dropped, so config, the resolved paths and the running
                    // networks are all still the ones that were working a tick ago.
                    tracing::error!(
                        change = describe_change(&change),
                        error = %e,
                        "policy change failed; keeping the policy that was running"
                    );
                    // Recorded against the slot so the failure outlives the log line: it is
                    // what `robot.policies` shows the caller polling for an outcome, and what
                    // makes health degraded until the slot is loaded or reset. It does not
                    // make the robot unhealthy — nothing about the release is wrong.
                    match change {
                        intents::PolicyChange::Slot { slot, .. } => {
                            slot_errors.set(slot, e);
                            state.policy_slots.store(Arc::new(slot_report(
                                &policy_params,
                                &policy_cfg,
                                &slot_errors,
                            )));
                        }
                        // A reload or a whole-robot reset names no slot to hang this on, and
                        // without somewhere to put it the failure was a log line on the robot
                        // and silence on the wire — while `robot.setSkill` answered "accepted"
                        // and triggered exactly this reload. Degraded, not unhealthy: the robot
                        // is still running what it had, so there is nothing for a rollback to
                        // repair.
                        intents::PolicyChange::Reload | intents::PolicyChange::ResetAll => {
                            state.policy_change_error.store(Some(Arc::new(e)));
                        }
                    }
                }
            }
        }

        let mut recovery_policy = false;
        let mut tracking_limits = &walk_limits;
        let mut recovery_handoff = false;
        if trial {
            use ground_recovery::Step;
            let mut recovery = state.recovery.lock().unwrap();
            if recovery.active() {
                if recovery.id() != recovery_request_id {
                    recovery_request_id = recovery.id();
                    recovery_feedback = None;
                    recovery_was_policy = false;
                    trial_homed = false;
                    trial_home_samples = 0;
                    trial_fault = None;
                    if bringup == Bringup::Ready
                        && !was_driving
                        && safety.execution_status().is_some_and(|driver| driver.armed)
                    {
                        recovery.entry_hold = last_issued;
                    }
                    hold = recovery
                        .entry_hold
                        .unwrap_or_else(|| coast.known_positions(hold));
                    intents.stop();
                    intents.clear_driver_pose();
                    if let Some(c) = controller.as_mut() {
                        c.reset_for_home();
                    }
                }
                if maintenance_at_tick_start
                    || powered_off
                    || shutdown_sit.is_some()
                    || mode_change.is_some()
                    || pending_swap.is_some()
                    || matches!(bringup, Bringup::Homing { .. })
                    || in_limp_fall
                    || policy_cfg.mode != Mode::Walk
                {
                    recovery.fail("ground recovery interrupted by a control or power transition");
                }
            }
            let fresh_imu = safety.imu_ready() && safety.imu_stale().run == 0;
            if recovery.active()
                && fresh_imu
                && let Some(sample) = fresh
            {
                recovery_feedback = Some((tick_start, sample));
            }
            let can_walk = controller.is_some()
                && policy_cfg.profile.is_hd1910()
                && policy_cfg.mode == Mode::Walk
                && period == Duration::from_millis(20);
            let config = &params.safety.ground_recovery;
            let step = recovery.step(
                tick_start,
                fresh.as_ref().filter(|_| fresh_imu),
                can_walk,
                config,
            );
            if matches!(step, Step::Policy | Step::Hold(_)) && bringup == Bringup::Limp {
                drop(recovery);
                state
                    .protocol_restart_relaxed
                    .store(false, Ordering::Release);
                let armed = if safety.execution_status().is_some_and(|d| d.armed) {
                    Ok(())
                } else {
                    safety.set_torque(true)
                };
                recovery = state.recovery.lock().unwrap();
                match armed {
                    Ok(()) => bringup = Bringup::Ready,
                    Err(e) => {
                        recovery.fail_request(
                            recovery_request_id,
                            &format!("ground recovery could not arm the joints: {e}"),
                        );
                        intents.request_relax();
                    }
                }
            }
            if recovery.active() && recovery.id() == recovery_request_id {
                trial_homed = !config.active_balance() && recovery.standing();
                match step {
                    Step::Hold(q) => hold = q,
                    Step::Policy | Step::HandOff => {
                        recovery_policy = true;
                        tracking_limits = if recovery.recovering_from_ground() {
                            &rising_limits
                        } else {
                            &recovery_limits
                        };
                        recovery_handoff = matches!(step, Step::HandOff);
                        if recovery_handoff {
                            twist_ema = [0.0; 3];
                            head_ema = [0.0; 4];
                            body_ema = [0.0; 3];
                        }
                        if !recovery_was_policy {
                            hold = coast.known_positions(hold);
                            trial_previous_target = hold;
                            trial_activation =
                                Some((tick_start, hold, recovery.activation_duration));
                            controller
                                .as_mut()
                                .expect("recovery checked policy")
                                .reset_from_hold(hold);
                        }
                        command = PolicyCommand::default();
                    }
                    _ => {}
                }
                snapshot.enabled = false;
            } else if recovery_was_active || matches!(step, Step::Abort) {
                let static_abort = matches!(step, Step::Abort)
                    && !recovery_was_policy
                    && !config.active_balance()
                    && bringup == Bringup::Ready;
                let keep = if static_abort {
                    recovery.stopped_static_hold(
                        tick_start,
                        last_issued,
                        recovery_feedback.as_ref(),
                        fresh.as_ref(),
                    )
                } else {
                    None
                };
                hold = keep.unwrap_or_else(|| coast.known_positions(hold));
                trial_homed = false;
                snapshot.enabled = false;
                intents.set_enabled(false);
            }
            recovery_was_active = recovery.active();
            recovery_was_policy = recovery_policy;
        }
        state.homed.store(
            bringup == Bringup::Ready && (!trial || trial_homed),
            Ordering::Relaxed,
        );
        // Beside `homed` and for the same reason: a client deciding what to press needs the
        // robot's answer, not its own guess. No controller means no seat to be in.
        state.sitting.store(
            controller.as_ref().is_some_and(|c| c.is_sitting()),
            Ordering::Relaxed,
        );

        // The policy must not start on an unconverged orientation filter — the first
        // seconds of projected gravity are whatever the filter is mid-way through deciding,
        // and a gait stepping against that horizon is the prototype's "crazy start".
        let imu_warm = safety.imu_ready();
        if snapshot.enabled && !imu_warm && !warned_imu_warming {
            tracing::warn!(
                "IMU converging (keep the robot still) — the policy starts when it is ready"
            );
            warned_imu_warming = true;
        }

        // Drive with fresh feedback or within the bounded three-tick coast window.
        // Beyond that, hold the last measured pose until feedback and IMU recover.
        //
        // And only once the ramp is done, or the policy's first step would come from wherever the
        // robot was slumped. A fall does not stop the driving, as the prototype does not
        // stop it: the policy keeps going and the humans stay in charge.
        let driving = (snapshot.enabled || recovery_policy)
            && bringup == Bringup::Ready
            && controller.is_some()
            // The limp-fall sequence owns the robot for its duration: the whole point is
            // that the policy is *not* driving while the robot falls, lands and is posed.
            && !in_limp_fall
            && sensors.is_some()
            && imu_warm
            && feedback_step != FeedbackStep::Hold
            && !powered_off;

        if driving && !was_driving {
            let reset = reset_on_resume(stopped_driving_at, tick_start);
            if trial && reset && !recovery_policy {
                trial_previous_target = hold;
                trial_activation = Some((
                    tick_start,
                    trial_previous_target,
                    trial_safety::POLICY_ACTIVATION_RAMP,
                ));
            }
            // Starting fresh: a stale previous action in the observation, or a filter
            // anchored to where the robot was a minute ago, would both show up as a lurch.
            //
            // Only after a real pause, though. Past `COAST_TICKS` of a bad bus this edge
            // fires again within a few ticks, and resetting then re-introduces exactly the
            // discontinuity the reset is for: a zeroed action the policy observes, and a
            // low-pass filter with no anchor.
            if reset
                && !recovery_policy
                && let Some(controller) = controller.as_mut()
            {
                if trial {
                    controller.reset_from_hold(trial_previous_target);
                } else {
                    controller.reset();
                }
            }
        }
        if trial && !driving && !snapshot.enabled {
            trial_activation = None;
        }
        if !driving && (was_driving || (was_waiting_for_imu && !snapshot.enabled)) {
            stopped_driving_at = Some(tick_start);
            if !snapshot.enabled && !recovery_was_active {
                // Even a brief explicit disable ends the recurrent episode. The resume
                // grace period below is for dropped sensor reads, not a user's stop.
                if let Some(controller) = controller.as_mut() {
                    if trial {
                        controller.reset_for_home();
                    } else {
                        controller.reset();
                    }
                }
                // Native Start-off uses HOME. HD1910 disable/EOF holds the measured
                // pose; only an explicit driver-owned park may move on from this hold.
                hold = if trial {
                    coast.known_positions(hold)
                } else {
                    DEFAULT_POSITION
                };
            } else if !recovery_was_active {
                // A short walk IMU gap holds the last issued goal. Other interruptions hold
                // measured positions. Capture once so load cannot ratchet the hold downward.
                //
                // Deliberately not gated on a sample arriving this tick: the stop that
                // matters most is the one caused by a read failing, and requiring a reading
                // then is requiring the thing that just failed.
                hold = if feedback_step == FeedbackStep::Hold {
                    last_issued.unwrap_or_else(|| coast.known_positions(hold))
                } else {
                    coast.known_positions(hold)
                };
            }
        }
        was_driving = driving;

        if trial && !snapshot.enabled && intents.parking() {
            // The owner explicitly stopped. No torque operation is permitted on this
            // path, and no delayed HOME is retained if the sensors or session change.
            let available = bringup == Bringup::Ready
                && trial_fault.is_none()
                && !in_limp_fall
                && !powered_off
                && !state.servo_session_active.load(Ordering::Acquire)
                && shutdown_sit.is_none()
                && !safety.fallen()
                && imu_warm
                && safety.imu_stale().run == 0
                && safety.execution_status().is_some_and(|driver| driver.armed);
            let measured = coast.known_positions(hold);
            trial_homed = false;
            state.homed.store(false, Ordering::Release);
            let step = if available {
                parking
                    .get_or_insert_with(|| park::Park::new(tick_start, measured))
                    .step(tick_start, fresh.as_ref())
            } else {
                park::Step::Abort(
                    "parking interrupted; check feedback and upright posture before initialization",
                )
            };
            match step {
                park::Step::Holding(target) => hold = target,
                park::Step::Home => {
                    hold = DEFAULT_POSITION;
                    trial_homed = true;
                    state.homed.store(true, Ordering::Release);
                    intents.cancel_park();
                    parking = None;
                }
                park::Step::Abort(reason) => {
                    hold = measured;
                    trial_fault.get_or_insert_with(|| reason.to_owned());
                    intents.cancel_park();
                    parking = None;
                }
            }
        } else if parking.take().is_some() {
            hold = coast.known_positions(hold);
        }

        // Voltage adaptation: the servos' effective kP tracks their supply, so scaling the
        // action by (nominal / measured) holds the robot's response steady as the pack
        // sags. The EMA is clamped to a plausible band so a bad reading cannot become a
        // wild scale.
        let scale_mult = if policy_cfg.voltage_adapt && battery_v > 0.0 {
            policy_cfg.nominal_voltage / battery_v.clamp(6.0, 9.5)
        } else {
            1.0
        };

        let (mut targets, gain, moving, policy_label) = match (driving, sensors.as_ref()) {
            // The limp-fall sequence, before anything else — `driving` is false throughout,
            // so without this it would fall through to the hold branch and the robot would
            // be commanded its pre-fall pose at walking gain, which is precisely the thing
            // the mode exists to stop.
            //
            // `moving` stays true for the whole sequence: the joints are travelling (down,
            // then back to the pose), and `safeToRestart` must not say yes in the middle of
            // a fall.
            _ if in_limp_fall => match limp_fall {
                // Command the joints where they already are, at limp gain. Following the
                // measurement rather than holding a fixed pose is what makes it soft: a
                // fixed target grows an error as the robot collapses, and an error at any
                // gain is a motor pushing back against the floor.
                LimpFall::Limp { .. } => (
                    coast.known_positions(hold),
                    params.safety.gain_limp,
                    true,
                    "limp_fall".into(),
                ),
                LimpFall::Posing { .. } => (
                    // Past the end of the ramp the target is the pose itself — the state
                    // machine above clears `Posing` on the same tick, so this is the one
                    // frame where the two can disagree.
                    limp_fall
                        .pose_target(tick_start, limp_fall_pose)
                        .unwrap_or(DEFAULT_POSITION),
                    params.safety.limp_fall_pose_gain,
                    true,
                    "limp_pose".into(),
                ),
                LimpFall::Idle => unreachable!("in_limp_fall excludes Idle"),
            },
            (true, Some(sensors)) => {
                let controller = controller.as_mut().expect("driving implies a controller");
                match controller.step(sensors, &command, snapshot.pose.active, dt, scale_mult) {
                    Ok(step) if !trial => {
                        (
                            step.targets,
                            step.gain,
                            // A scripted move is motion whatever the twist says; so is walking.
                            step.busy || command.twist_magnitude() > 0.0,
                            step.label,
                        )
                    }
                    Ok(step) => {
                        // Reject non-finite model proposals before startup easing can
                        // obscure their origin. No extra home-offset envelope is applied.
                        let proposal_fault = if recovery_policy && step.label != "walk" {
                            Some("ground recovery requires the velstand walk slot".into())
                        } else {
                            trial_safety::target_violation(&step.targets, &step.targets)
                        };
                        let targets = trial_activation
                            .map(|(started, anchor, duration)| {
                                trial_safety::activation_ramp_targets(
                                    &step.targets,
                                    &anchor,
                                    tick_start.saturating_duration_since(started),
                                    duration,
                                )
                            })
                            .unwrap_or(step.targets);
                        let violation = proposal_fault.or_else(|| {
                            trial_safety::target_violation(&targets, &trial_previous_target)
                        });
                        if let Some(detail) = violation {
                            intents.set_enabled(false);
                            trial_fault = Some(format!("target envelope exceeded: {detail}"));
                            tracing::error!(
                                %detail,
                                rejected_targets = ?step.targets,
                                ramped_targets = ?targets,
                                previous_targets = ?trial_previous_target,
                                "trial target envelope exceeded; explicit re-enable required"
                            );
                            (
                                coast.known_positions(hold),
                                policy_cfg.gain,
                                false,
                                "trial_fault".into(),
                            )
                        } else {
                            (
                                targets,
                                step.gain,
                                step.busy || command.twist_magnitude() > 0.0,
                                step.label,
                            )
                        }
                    }
                    Err(e) => {
                        if trial {
                            intents.set_enabled(false);
                            trial_fault = Some(format!("inference failed: {e}"));
                        }
                        tracing::warn!(error = %e, "inference failed; holding");
                        (hold, policy_cfg.gain, false, "held".into())
                    }
                }
            }
            // Ramping to the home pose. `moving` is true, because it is: the joints are travelling,
            // and `safeToRestart` must not say yes in the middle of it.
            _ if bringup.homing_target(tick_start).is_some() => (
                bringup
                    .homing_target(tick_start)
                    .expect("just checked it is Some"),
                policy_cfg.gain,
                true,
                "homing".into(),
            ),
            // A trial ramp is only the approach. Keep commanding home after its two-second
            // interpolation ends while waiting for three fresh stationary feedback samples;
            // otherwise the old `hold` target pulls the joints away before confirmation.
            _ if let Some(target) =
                trial_home_confirmation_target(trial, bringup, tick_start, trial_home_samples) =>
            {
                (target, policy_cfg.gain, true, "homing_confirm".into())
            }
            _ if parking.is_some() => (hold, policy_cfg.gain, true, "parking".into()),
            _ => (hold, policy_cfg.gain, false, "held".into()),
        };
        state.moving.store(moving, Ordering::Relaxed);

        // The theremin: a hand's distance in front of the beak, turned into a note and a
        // mouth opening. Before the mouth is written, because while an instrument is up it
        // *is* what the mouth is doing — the intent from a client is not competing with it.
        let mut theremin_state = None;
        if !maintenance_before_intents && let Some(instrument) = theremin.as_mut() {
            // Whether an instrument could be picked up right now, for the IPC side to
            // refuse on. Republished every tick because the sensor can go away under a
            // running daemon.
            state.theremin_ready.store(
                instrument.has_frames() && voice.is_some(),
                Ordering::Relaxed,
            );
            if let Some(active) = intents.take_theremin_request() {
                instrument.set_active(active);
            }
            // Nothing takes the instrument away but asking. Walking used to drop it, because
            // a captured background is a picture of one spot — with no background there is
            // nothing to invalidate, and a duck that plays while it walks is a feature.
            let note = instrument.tick(tick_start);
            match note {
                Some(note) => {
                    let mut block = note.state;
                    // Silence keeps the last pitch rather than gliding to the bottom of the
                    // range: a fade at the note you were playing is a note ending, and a fade
                    // on the way down is a note falling over.
                    let level = match note.closeness {
                        Some(closeness) => {
                            if let Some(voice) = voice.as_mut()
                                && let Some(hz) = voice.theremin_hz_at(closeness)
                            {
                                theremin_hz = hz;
                            }
                            block.note_hz = Some(theremin_hz);
                            1.0
                        }
                        None => 0.0,
                    };
                    if let Some(voice) = voice.as_mut() {
                        // Idempotent, so this is also what picks the instrument up on the
                        // first tick after the request — there is no separate start edge to
                        // get wrong.
                        if voice.theremin_start() {
                            voice.theremin_set(theremin_hz, level, note.mouth);
                        }
                    }
                    // Whatever the policy is doing, unlike the mouth *intent* below. The
                    // mouth is not part of any policy, and a duck playing a theremin while
                    // sitting — which is how anyone will first try this — has to be able to
                    // open its beak: gating on `driving` made the visible half of the whole
                    // gesture silently absent on a sitting robot.
                    if snapshot.enabled && bringup == Bringup::Ready {
                        targets[duck_control::model::MOUTH_INDEX] =
                            duck_control::model::mouth_target(note.mouth);
                    }
                    theremin_state = Some(block);
                }
                // The instrument is down. Putting the voice down too is idempotent, so this
                // covers both "it was just dropped" and "there has never been one".
                None => {
                    if let Some(voice) = voice.as_mut() {
                        voice.theremin_stop();
                    }
                }
            }
        }

        // The chorale: where in the piece the ensemble is, and this duck's line of it. Before the
        // mouth, like the theremin, because while a duck is singing its beak is doing that.
        let mut chorale_state = None;
        if !maintenance_before_intents && let Some(ensemble) = chorale.as_mut() {
            if let Some((active, piece_pin)) = intents.take_chorale_request() {
                ensemble.set_active(active, tick_start, piece_pin);
            }
            for heard in intents.take_chorale_heard() {
                ensemble.heard(&heard, tick_start);
            }
            let tick = ensemble.tick(tick_start);
            if let Some(advertise) = tick.advertise {
                // Handed to whatever `btd` connection is subscribed. Only when it changes, which
                // is about once a beat rather than fifty times a second.
                let _ = state.chorale_tx.send(advertise);
            }
            // The mouth: a target from the vowel being sung, written on every tick **while a
            // chorale is up** — which is the bug this replaced. Writing it only while a note
            // actually sounded left the target at whatever the hold pose had put there between
            // notes, so a beak could simply stay open.
            //
            // "While a chorale is up" and not "while this robot may sing", which was the *second*
            // bug: owning the mouth whenever `[chorale] accept` was true meant the trigger could
            // not open it any more, on a robot that was not singing and might never sing. Opting in
            // grants the chorale nothing until it is actually running.
            let mut head_target = [0.0f64; 4];
            let mouth_target = match tick.singing {
                Some((part, beats)) => {
                    if let Some(voice) = voice.as_mut()
                        && voice.sing_start(ensemble.score(), part)
                    {
                        voice.sing_at(beats, true);
                    }
                    let line = ensemble.score().line(part);
                    let (mut low, mut high) = (127.0f64, 0.0f64);
                    let mut current = None;
                    for note in line {
                        low = low.min(f64::from(note.midi));
                        high = high.max(f64::from(note.midi));
                        if beats >= note.start_beat && beats < note.end_beat() {
                            current = Some(*note);
                        }
                    }
                    match current {
                        Some(note) => {
                            // Where this note sits in the duck's own line, for the head lift.
                            let reach = ((f64::from(note.midi) - low) / (high - low).max(1.0))
                                .clamp(0.0, 1.0);
                            head_target = chorale::head_expression(beats, reach);
                            // The audio releases the last 8% of a note so a repeated pitch
                            // re-articulates; the beak does the same, visibly — without this a
                            // run of same-vowel notes reads as one long weird note.
                            let sung = (beats - note.start_beat) / note.beats;
                            if sung < 0.92 {
                                note.vowel.open()
                            } else {
                                note.vowel.open() * 0.2
                            }
                        }
                        // Between notes: beak closed, but keep swaying — a singer breathing is
                        // still part of the choir.
                        None => {
                            head_target = chorale::head_expression(beats, 0.0);
                            0.0
                        }
                    }
                }
                None => {
                    if let Some(voice) = voice.as_mut() {
                        voice.sing_stop();
                    }
                    0.0
                }
            };
            if ensemble.active() {
                // Slewed, not snapped. A vowel is a step — `ah` is 0.90 and `mm` is 0.05 — and a
                // servo asked to jump between them on a 20 ms tick twitches rather than sings.
                // The head rides the same slew: the sway targets are already smooth sinusoids,
                // and the slew is what makes the *start and stop* of singing gentle.
                let alpha = (period.as_secs_f64() / CHORALE_MOUTH_TAU_S).clamp(0.0, 1.0);
                chorale_mouth += (mouth_target - chorale_mouth) * alpha;
                for (offset, target) in chorale_head.iter_mut().zip(head_target) {
                    *offset += (target - *offset) * alpha;
                }
                if snapshot.enabled && bringup == Bringup::Ready {
                    targets[duck_control::model::MOUTH_INDEX] =
                        duck_control::model::mouth_target(chorale_mouth);
                }
                chorale_state = Some(proto::ChoraleState {
                    listening: true,
                    part: tick.singing.map(|(part, _)| part.as_str().to_owned()),
                    beats: tick.singing.map(|(_, beats)| beats),
                    joining: tick.joining,
                    voices: tick.voices as u32,
                });
            } else {
                // Nothing on the wire and nothing on the servo: the mouth belongs to whoever else
                // wants it, which is the trigger — and the head settles back to where it was
                // asked to look, through the same slew rather than a snap.
                chorale_mouth = 0.0;
                let alpha = (period.as_secs_f64() / CHORALE_MOUTH_TAU_S).clamp(0.0, 1.0);
                for offset in chorale_head.iter_mut() {
                    *offset += (0.0 - *offset) * alpha;
                }
            }
        }

        // The mouth is not part of any policy; the intent is the only thing that moves it.
        // Only while driving — a held or homing robot keeps whatever its hold pose says, so
        // a restart cannot snap a mouth.
        if driving && !recovery_policy && theremin_state.is_none() && chorale_state.is_none() {
            targets[duck_control::model::MOUTH_INDEX] =
                duck_control::model::mouth_target(snapshot.mouth);
        }

        let walking = trial && driving && policy_label == "walk";
        let holding_walk = feedback_step == FeedbackStep::Hold
            && snapshot.enabled
            && bringup == Bringup::Ready
            && !in_limp_fall
            && !powered_off
            && !recovery_was_active;
        if holding_walk {
            targets = hold;
        } else if !walking {
            walk_feedback = WalkFeedback::Inactive;
        }
        // Keep a pause due to bad sensor data in the trace, but preserve the last
        // recording when the operator stops, relaxes, or starts another skill.
        recording_walk = walking
            || (recording_walk
                && snapshot.enabled
                && !driving
                && bringup == Bringup::Ready
                && !in_limp_fall);
        if holding_walk {
            walk_guard.interrupt_tracking();
        } else if !walking {
            walk_guard.reset();
        }
        let t_ns = tick_start
            .saturating_duration_since(state.started)
            .as_nanos() as u64;
        let report_tracking = trial
            && driving
            && fresh.is_some()
            && tick_start.duration_since(trial_tracking_report_at) >= Duration::from_secs(1);
        let mut walk_frame = (recording_walk || report_tracking).then(|| trial_safety::WalkFrame {
            t_ns,
            imu_ready: imu_warm,
            requested_twist: snapshot.command.twist,
            applied_twist: command.twist,
            requested: targets,
            previous_issued: last_issued,
            feedback: fresh.as_ref().map(|sample| sample.positions),
            ..Default::default()
        });

        // Studio maintenance is executed only by the bus-owning control loop.
        let mut maintenance_command_executed = false;
        if let Some(request) = state.servo_maintenance.try_next() {
            if fresh.is_none() || !state.servo_session_active.load(Ordering::Acquire) {
                request.complete(Err(
                    "servo feedback unavailable or maintenance session ended".into(),
                ));
            } else if request.expired() {
                request.complete(Err(
                    "servo maintenance request expired before execution".into()
                ));
            } else {
                // A lease may end concurrently after this operation. Never write a normal
                // target later in the same tick using the pre-maintenance sensor sample.
                maintenance_command_executed = true;
                if matches!(
                    &request.command,
                    proto::ServoSessionCommand::SetTorque { on: false, .. }
                ) {
                    // Remember intent before touching the bus. A partial broadcast/error must
                    // trigger a second verified off attempt and native-state restoration at handoff.
                    state
                        .servo_maintenance_torque_off
                        .store(true, Ordering::Release);
                }
                let result = safety
                    .servo_maintenance(&request.command)
                    .map_err(|e| e.to_string());
                if result.is_ok()
                    && let proto::ServoSessionCommand::SetTorque { on, .. } = &request.command
                {
                    state
                        .servo_maintenance_torque_off
                        .store(!on, Ordering::Release);
                }
                request.complete(result);
            }
        }
        let lease_expired = state
            .servo_session
            .lock()
            .map(|mut lease| {
                if lease
                    .as_ref()
                    .is_some_and(|active| active.last_seen.elapsed() >= SERVO_SESSION_TTL)
                {
                    *lease = None;
                    true
                } else {
                    false
                }
            })
            .unwrap_or(false);
        if lease_expired {
            state.servo_session_active.store(false, Ordering::Release);
            if state
                .servo_maintenance_torque_off
                .swap(false, Ordering::AcqRel)
            {
                intents.request_relax();
            }
            tracing::warn!(
                "servo maintenance lease expired; normal control will resume from a fresh sample"
            );
        }
        let maintenance_active = maintenance_blocks_control(
            state.servo_session_active.load(Ordering::Acquire),
            maintenance_command_executed,
        );
        if maintenance_active {
            if trial {
                trial_homed = false;
                trial_home_samples = 0;
                state.homed.store(false, Ordering::Relaxed);
                intents.set_enabled(false);
            }
            if let Some(instrument) = theremin.as_mut() {
                instrument.set_active(false);
            }
            if let Some(ensemble) = chorale.as_mut() {
                ensemble.set_active(false, tick_start, None);
            }
            if let Some(voice) = voice.as_mut() {
                voice.theremin_stop();
                voice.sing_stop();
            }
            if let Some(controller) = controller.as_mut() {
                controller.reset();
            }
            chorale_mouth = 0.0;
            chorale_head = [0.0; 4];
            maintenance_was_active = true;
        } else {
            if maintenance_was_active && let Some(sensors) = fresh.as_ref() {
                hold = sensors.positions;
                targets = hold;
                let _ = coast.sample(Some(*sensors));
                stopped_driving_at = Some(tick_start);
                maintenance_was_active = false;
            }
            // Safety latches explicit torque-off, including Studio maintenance torque-off.
            // A handoff must not resume normal hold writes until an explicit torque enable.
            if !maintenance_was_active {
                if recovery_was_active {
                    let recovery = state.recovery.lock().unwrap();
                    if !recovery.active() || recovery.id() != recovery_request_id {
                        // A lease release / stop can land while inference is in flight.
                        recovery_policy = false;
                        hold = coast.known_positions(hold);
                        targets = hold;
                    }
                }
                if trial
                    && driving
                    && !trial_safety::targets_valid(&targets, &trial_previous_target)
                {
                    intents.set_enabled(false);
                    let detail = trial_safety::target_violation(&targets, &trial_previous_target)
                        .expect("rejected target has a violation");
                    tracing::error!(%detail, rejected_targets = ?targets,
                        "final target envelope exceeded");
                    trial_fault = Some(format!("final target envelope exceeded: {detail}"));
                    targets = coast.known_positions(hold);
                }
                if walking
                    && (intents.enabled() || recovery_policy)
                    && let Some(frame) = walk_frame.as_mut()
                {
                    match walk_guard.prepare(
                        t_ns,
                        period,
                        frame.feedback.as_ref(),
                        last_issued.as_ref(),
                        &targets,
                        tracking_limits,
                    ) {
                        Ok(step) => {
                            targets = step.targets;
                            frame.rate_limited_mask = step.rate_limited_mask;
                            frame.recovery_paced_mask = step.recovery_paced_mask;
                        }
                        Err(fault) => {
                            // Leave the policy explicitly disabled. A fault is not a park
                            // request: do not pull a sagging or fallen robot back to HOME.
                            intents.set_enabled(false);
                            hold = coast.known_positions(hold);
                            targets = hold;
                            frame.violation = Some(fault);
                            trial_fault = Some(fault.to_string());
                            tracing::error!(%fault, "walk protection stopped the policy");
                        }
                    }
                }
                match safety.apply(targets, hold, gain) {
                    Ok(applied) => {
                        if trial {
                            if let Some(receipt) = applied.written {
                                if recovery_was_active {
                                    let mut recovery = state.recovery.lock().unwrap();
                                    if recovery_handoff {
                                        if !walking || !recovery_policy || trial_fault.is_some() {
                                            recovery.fail_request(
                                                recovery_request_id,
                                                trial_fault.as_deref().unwrap_or(
                                                    "walking policy interrupted during handoff",
                                                ),
                                            );
                                        } else if recovery.complete_handoff(recovery_request_id) {
                                            // Input stays gated through inference, guard checks and the servo write.
                                            intents.stop();
                                            intents.clear_driver_pose();
                                            state.skills_ready.store(true, Ordering::Release);
                                            intents.set_enabled(true);
                                            balance_drive =
                                                params.safety.ground_recovery.active_balance();
                                            recovery_was_active = false;
                                            recovery_was_policy = false;
                                        }
                                    } else {
                                        recovery.policy_issued(
                                            recovery_request_id,
                                            recovery_policy && walking && trial_fault.is_none(),
                                            trial_activation.is_some_and(|(since, _, _)| {
                                                tick_start.saturating_duration_since(since)
                                                    >= trial_safety::POLICY_ACTIVATION_RAMP
                                            }),
                                        );
                                    }
                                }
                                last_issued = Some(receipt.positions);
                                trial_previous_target = receipt.positions;
                                if walking
                                    && !recovery_was_active
                                    && intents.enabled()
                                    && trial_fault.is_none()
                                    && fresh.is_some()
                                    && imu_current
                                {
                                    walk_feedback = WalkFeedback::Tracking(feedback_at);
                                }
                                if let Some(frame) = walk_frame.as_mut() {
                                    frame.issued = Some(receipt.positions);
                                    frame.clamps_total = Some(receipt.clamps_total);
                                    for (axis, clamped) in receipt.clamped.iter().enumerate() {
                                        if *clamped {
                                            frame.range_limited_mask |= 1 << axis;
                                        }
                                    }
                                }
                            } else {
                                if recovery_was_active && bringup == Bringup::Ready {
                                    state.recovery.lock().unwrap().fail_request(
                                        recovery_request_id,
                                        "no confirmed servo write during ground recovery",
                                    );
                                }
                                last_issued = None;
                                walk_feedback = WalkFeedback::Inactive;
                                walk_guard.interrupt_tracking();
                            }
                        }
                        limits.extend(applied.limits);
                    }
                    // A failed transaction leaves the last goal in place. Retry next tick,
                    // rather than turning a transport hiccup into a latched policy fault.
                    Err(e) => {
                        if recovery_was_active {
                            state.recovery.lock().unwrap().fail_request(
                                recovery_request_id,
                                &format!("ground recovery write failed: {e}"),
                            );
                        }
                        walk_guard.interrupt_tracking();
                        if parking.take().is_some() {
                            intents.cancel_park();
                            hold = coast.known_positions(hold);
                            trial_fault = Some(format!("parking write failed: {e}"));
                        }
                        tracing::warn!(error = %e, "bus write failed");
                    }
                }
            }
        }

        if maintenance_was_active || maintenance_command_executed || maintenance_before_intents {
            walk_guard.reset();
            walk_feedback = WalkFeedback::Inactive;
            last_issued = None;
            recording_walk = false;
        } else if let Some(frame) = walk_frame {
            if report_tracking
                && let (Some(previous), Some(feedback)) = (frame.previous_issued, frame.feedback)
            {
                trial_tracking_report_at = tick_start;
                let errors = trial_safety::tracking_errors(&previous, &feedback);
                tracing::info!(
                    requested = ?frame.requested_twist, applied = ?frame.applied_twist,
                    previous_targets = ?previous, targets = ?frame.requested, issued = ?frame.issued,
                    positions = ?feedback, errors_rad = ?errors,
                    joint_ids = ?duck_control::model::joint_ids(state.leg_ids_mirrored),
                    policy = %policy_label, "trial joint tracking diagnostic; errors are not a hardware diagnosis"
                );
            }
            // Diagnostics must never delay a bus tick behind an RPC reader.
            if recording_walk && let Ok(mut trace) = state.walk_trace.try_lock() {
                trace.push(frame);
            }
        }

        if trial {
            if recovery_was_active && let Some(reason) = trial_fault.as_deref() {
                state
                    .recovery
                    .lock()
                    .unwrap()
                    .fail_request(recovery_request_id, reason);
            }
            let stamp = state.battery_sample_us.load(Ordering::Relaxed);
            state.execution.store(Some(Arc::new(proto::ExecutionHealth {
                ground_recovery: (policy_cfg.mode == Mode::Walk)
                    .then(|| state.recovery.lock().unwrap().status()),
                profile: if policy_cfg.profile == params::PolicyProfile::Hd1910SkillsV1 {
                    "hd1910-skills-v1".into()
                } else {
                    "hd1910-walk-v2".into()
                },
                policy_enabled: intents.enabled(),
                state: if trial_fault.is_some() {
                    "fault"
                } else if intents.enabled() {
                    "policy"
                } else if parking.is_some() {
                    "parking"
                } else if bringup == Bringup::Ready {
                    "holding"
                } else if matches!(bringup, Bringup::Homing { .. }) {
                    "homing"
                } else {
                    "limp"
                }
                .into(),
                fault: trial_fault.clone(),
                action_scale: policy_cfg.action_scale,
                head_lowpass: policy_cfg.head_lowpass.unwrap_or(1.0),
                legs_lowpass: policy_cfg.legs_lowpass.unwrap_or(1.0),
                driver: safety.execution_status(),
                battery_raw_v: (stamp > 0)
                    .then(|| f64::from_bits(state.battery_raw_v.load(Ordering::Relaxed))),
                battery_age_ms: (stamp > 0).then(|| {
                    (state.started.elapsed().as_micros() as u64).saturating_sub(stamp) / 1000
                }),
            })));
        }
        // Only assemble a frame when somebody is subscribed. On a robot nobody usually is,
        // and this would otherwise be a per-tick allocation on the thread that should not
        // be visiting the allocator without a reason.
        if state.state_tx.receiver_count() > 0
            && let Some(sensors) = sensors.as_ref()
        {
            let _ = state.state_tx.send(proto::RobotState {
                leg_ids_mirrored: state.leg_ids_mirrored,
                t: state.started.elapsed().as_secs_f64(),
                movement: proto::MoveState {
                    requested: snapshot.command.twist,
                    applied: command.twist,
                    limited_by: limits.iter().map(|l| limit_name(*l).to_owned()).collect(),
                },
                head: command.head,
                policy: policy_label.into_owned(),
                safety: proto::SafetyState {
                    fallen: safety.fallen(),
                    // Limp means "the robot is actually at limp gain" — which now happens
                    // in exactly one place, the limp-fall sequence riding a fall down. A
                    // bare fall verdict is a report, not a state.
                    limp: matches!(limp_fall, LimpFall::Limp { .. }),
                    gravity: sensors.imu.gravity,
                    gain: safety.gain(),
                },
                control_loop: proto::LoopState {
                    hz: f64::from_bits(state.achieved_hz.load(Ordering::Relaxed)),
                    missed: state.missed.load(Ordering::Relaxed),
                },
                joints: sensors.positions.to_vec(),
                targets: targets.to_vec(),
                odom: proto::OdomState {
                    position: odometry.position(),
                    yaw: odometry.yaw(),
                },
                theremin: theremin_state.clone(),
                chorale: chorale_state.clone(),
                t_ns: sensors_read_ns,
                imu: Some(proto::ImuState {
                    gyro: sensors.imu.gyro,
                    quat: sensors.imu.quat,
                }),
                frames: Some(mapping::frames_at(mapping::head_joints_of(
                    &sensors.positions,
                ))),
                skeleton: mapping::skeleton_at(&sensors.positions),
            });
        }

        let ticks = state.ticks.fetch_add(1, Ordering::Relaxed) + 1;
        state.last_tick_us.store(
            state.started.elapsed().as_micros() as u64,
            Ordering::Relaxed,
        );
        if tick_start.elapsed() > period {
            state.missed.fetch_add(1, Ordering::Relaxed);
        }

        window_ticks += 1;
        let window = window_start.elapsed();
        if window >= RATE_WINDOW {
            let hz = window_ticks as f64 / window.as_secs_f64();
            state.achieved_hz.store(hz.to_bits(), Ordering::Relaxed);
            window_start = Instant::now();
            window_ticks = 0;

            publish_slow_sensors(&mut safety, &state);

            if last_summary.elapsed() >= LOOP_SUMMARY_INTERVAL {
                tracing::info!(
                    total = ticks,
                    hz = format!("{hz:.1}"),
                    missed = state.missed.load(Ordering::Relaxed),
                    // Every dropped bus read in this window, reported or suppressed. The warnings
                    // above are rate-limited, so this is where the true rate lives.
                    bus_drops = bus_drops_window,
                    driving,
                    fallen = safety.fallen(),
                    battery_v = format!(
                        "{:.2}",
                        f64::from_bits(state.battery_v.load(Ordering::Relaxed))
                    ),
                    motor_max_c = format!(
                        "{:.0}",
                        f64::from_bits(state.motor_max_c.load(Ordering::Relaxed))
                    ),
                    cpu_c = format!(
                        "{:.0}",
                        f64::from_bits(state.cpu_temp_c.load(Ordering::Relaxed))
                    ),
                    "control loop"
                );
                last_summary = Instant::now();
                bus_drops_window = 0;
            }
        }
    }
    tracing::info!("control loop stopped");
}

/// Stable wire names for the reasons a command was altered.
///
/// Spelled out rather than `Debug`-formatted: this goes over the wire, and a client
/// branching on it must not break because a variant was renamed in Rust.
/// A path's file name, for reporting which policy is loaded. `None` for a path that ends in
/// something that is not a file name — reported as unknown rather than as an empty string,
/// which would read as "no policy".
fn file_name(path: &std::path::Path) -> Option<String> {
    Some(path.file_name()?.to_string_lossy().into_owned())
}

/// The sample a tick steps from, and how stale it may get.
///
/// Exists as a type rather than three variables in the loop because it *was* three variables
/// in the loop, and the bug lived in the gap between them: a failed read stopped the policy
/// for one tick, which commanded `hold` — a pose only ever assigned when driving stops, and
/// the assignment needed a sample, which is the one thing a failed read does not have. Mid
/// stride that meant one tick of "snap to the home pose" at full gain, then a controller
/// reset on the way back in. Roughly eight times a minute on a loaded board.
struct Coast {
    last: Option<duck_control::Sensors>,
    ticks: u32,
}

impl Coast {
    fn new() -> Self {
        Self {
            last: None,
            ticks: 0,
        }
    }

    /// Feed a tick's read result; get back what the policy may step from.
    fn sample(&mut self, fresh: Option<duck_control::Sensors>) -> Option<duck_control::Sensors> {
        match fresh {
            Some(sensors) => {
                self.ticks = 0;
                self.last = Some(sensors);
                Some(sensors)
            }
            None if self.ticks < COAST_TICKS => {
                self.ticks += 1;
                self.last
            }
            None => None,
        }
    }

    /// Where the joints were the last time anything was actually read — what a fallback
    /// holds. `fallback` covers the ticks before the first successful read.
    fn known_positions(&self, fallback: [f64; NUM_JOINTS]) -> [f64; NUM_JOINTS] {
        self.last.map_or(fallback, |sensors| sensors.positions)
    }
}

/// Whether resuming from `stopped_at` warrants resetting the controller.
///
/// The reset zeroes the action history the policy observes and drops the low-pass anchor.
/// After a real pause that is right — the robot may be somewhere else entirely. After a
/// 20 ms bus hiccup it is itself the discontinuity the reset exists to prevent.
fn reset_on_resume(stopped_at: Option<Instant>, now: Instant) -> bool {
    stopped_at.is_none_or(|since| now.duration_since(since) >= RESET_AFTER_PAUSE)
}

fn gate_walk_feedback(
    step: FeedbackStep,
    intents: &Intents,
    snapshot: &mut intents::Snapshot,
    twist_ema: &mut [f64; 3],
) {
    if step != FeedbackStep::Normal {
        // Also discard the smoothing tail and the command that was snapshotted this tick.
        intents.stop();
        snapshot.command.twist = [0.0; 3];
        *twist_ema = [0.0; 3];
    }
    if matches!(step, FeedbackStep::Stop(_)) {
        intents.set_enabled(false);
        snapshot.enabled = false;
    }
}

fn hd1910_walk_limits(config: &params::WalkProtection) -> trial_safety::WalkLimits {
    let mut limits = trial_safety::WalkLimits {
        tracking_duration: Duration::from_millis(config.tracking_duration_ms.unwrap_or(0)),
        ..Default::default()
    };
    for (i, name) in duck_control::JOINT_NAMES.iter().copied().enumerate() {
        if params::WalkProtection::is_leg(name) {
            let rate = config
                .max_velocity_deg_s
                .get(name)
                .copied()
                .unwrap_or(params::WalkProtection::DEFAULT_LEG_RATE_DEG_S);
            limits.max_velocity_rad_s[i] = Some(rate.to_radians());
            limits.max_tracking_error_rad[i] = config
                .max_tracking_error_deg
                .get(name)
                .map(|v| v.to_radians());
        }
    }
    limits
}

/// Whether a voice bank has anything to play. One directory walk at startup: the bank is a
/// tree of per-tag directories, and an empty one (postinstall's `ensure-bank` failed, which
/// the hook deliberately downgrades to a warning) is exactly the case a `robot.sound` must
/// not answer "accepted" to.
fn has_any_wav(bank: &std::path::Path) -> bool {
    let Ok(tags) = std::fs::read_dir(bank) else {
        return false;
    };
    tags.filter_map(Result::ok).any(|tag| {
        std::fs::read_dir(tag.path()).is_ok_and(|mut wavs| {
            wavs.any(|w| w.is_ok_and(|w| w.path().extension().is_some_and(|ext| ext == "wav")))
        })
    })
}

fn limit_name(limit: duck_control::safety::Limit) -> &'static str {
    use duck_control::safety::Limit;
    match limit {
        Limit::Deadman => "deadman",
        Limit::Range => "joint_range",
        Limit::NotFinite => "not_finite",
    }
}

/// Sample and publish everything that does not need sampling every tick, once per
/// [`RATE_WINDOW`].
///
/// Not part of the tick. The voltage/temperature registers are a second bus transaction —
/// about a millisecond — which is nothing once a second and would be 5% of the budget at
/// 50 Hz. A second is also faster than a pack can drain or a servo can heat up.
///
/// Called from the loop thread because that thread owns the IO, and nothing else may touch
/// the bus: a transaction issued from the IPC side would interleave bytes with a tick and
/// corrupt both. The IMU counters come from the same `io`, so they are mirrored here rather
/// than reached for from the socket.
fn publish_slow_sensors<T: RobotIo>(io: &mut Safety<T>, state: &RobotState) {
    let stale = io.imu_stale();
    state.imu_stale_blocks.store(stale.total, Ordering::Relaxed);
    state.imu_stale_run.store(stale.run, Ordering::Relaxed);
    state.imu_ready.store(io.imu_ready(), Ordering::Relaxed);

    // Before the bus read, and unconditionally: this is a `sysfs` read that owes the motor bus
    // nothing, and a board cooking behind a blocked vent is *more* likely to be worth seeing on
    // a robot whose servos have stopped answering, not less.
    if let Some(celsius) = soc::hottest_zone_c() {
        state.cpu_temp_c.store(celsius.to_bits(), Ordering::Relaxed);
    }

    match io.slow_sensors() {
        Ok(slow) if slow.volts.is_finite() && slow.volts > 0.0 && slow.volts <= 16.8 => {
            state
                .battery_raw_v
                .store(slow.volts.to_bits(), Ordering::Relaxed);
            state.battery_sample_us.store(
                state.started.elapsed().as_micros() as u64,
                Ordering::Relaxed,
            );
            tracing::debug!(raw_v = slow.volts, "fresh motor battery sample");
            let previous = f64::from_bits(state.battery_v.load(Ordering::Relaxed));
            // Seed from the first reading rather than blending up from zero, which would
            // spend ten seconds reporting a battery flatter than it is.
            let smoothed = if previous > 0.0 {
                BATTERY_EMA_ALPHA * slow.volts + (1.0 - BATTERY_EMA_ALPHA) * previous
            } else {
                slow.volts
            };
            state.battery_v.store(smoothed.to_bits(), Ordering::Relaxed);

            // Temperature is not smoothed: a servo's case is already a slow signal, and an
            // EMA would only delay the one reading anybody cares about — the joint climbing
            // towards its overheat shutdown.
            let (hottest, max_c) = slow.temps_c.iter().enumerate().fold(
                (0usize, f64::MIN),
                |(best, high), (joint, &t)| {
                    if t > high { (joint, t) } else { (best, high) }
                },
            );
            let mean_c = slow.temps_c.iter().sum::<f64>() / slow.temps_c.len() as f64;
            state.motor_max_c.store(max_c.to_bits(), Ordering::Relaxed);
            state
                .motor_mean_c
                .store(mean_c.to_bits(), Ordering::Relaxed);
            state.motor_hottest.store(hottest as u32, Ordering::Relaxed);
        }
        Ok(_) => tracing::warn!("invalid battery sample rejected"),
        // Keep the last sample. A single failed transaction is ordinary on a serial bus, and
        // dropping to "unknown" over one would make the reported battery flicker. A bus that
        // is really gone already shows up in the verdict and in `bus.consecutive_errors`.
        Err(e) => tracing::debug!(error = %e, "slow-sensor read failed; keeping the last sample"),
    }
}

/// Own an endpoint even when no listener exists, as during startup or standalone init.
fn claim_lock(socket_path: &Path) -> std::io::Result<std::fs::File> {
    use std::fs::{OpenOptions, TryLockError};
    use std::io::{Error, ErrorKind};

    if let Some(parent) = socket_path.parent().filter(|p| !p.as_os_str().is_empty()) {
        std::fs::create_dir_all(parent)?;
    }

    // Append, rather than replace the extension: distinct --socket paths need distinct
    // locks. Never unlink this file, even at shutdown — a waiter could already have the
    // old inode open. The kernel releases the lock on exit, including SIGKILL.
    let mut lock_path = socket_path.as_os_str().to_os_string();
    lock_path.push(".lock");
    let lock = OpenOptions::new()
        .create(true)
        .read(true)
        .write(true)
        .truncate(false)
        .open(lock_path)?;
    match lock.try_lock() {
        Ok(()) => (),
        Err(TryLockError::WouldBlock) => {
            return Err(Error::new(
                ErrorKind::AddrInUse,
                "another robotd owns this socket",
            ));
        }
        Err(TryLockError::Error(e)) => return Err(e),
    }
    Ok(lock)
}

/// Claim one daemon endpoint, including the window before there is a listener to probe.
async fn claim_socket(socket_path: &Path) -> std::io::Result<(std::fs::File, UnixListener)> {
    use std::io::ErrorKind;
    use std::os::unix::fs::{FileTypeExt, PermissionsExt};

    let lock = claim_lock(socket_path)?;
    // Before bind, not after it. A regular file or a symlink at the path is a typo, and it is
    // refused here on every platform rather than left to the kernel: Linux fails to bind over
    // either, which is what made this look enforced, but macOS follows a dangling symlink and
    // creates the socket at its target, so a daemon there came up serving through a path nobody
    // asked for. That is the one platform `cargo test --workspace` is promised on.
    match std::fs::symlink_metadata(socket_path) {
        Ok(existing) if !existing.file_type().is_socket() => {
            return Err(std::io::Error::new(
                ErrorKind::AddrInUse,
                "the socket path exists and is not a socket; refusing to bind over it",
            ));
        }
        Ok(_) => (),
        Err(e) if e.kind() == ErrorKind::NotFound => (),
        Err(e) => return Err(e),
    }
    let listener = match UnixListener::bind(socket_path) {
        Ok(listener) => listener,
        Err(e) if e.kind() == ErrorKind::AddrInUse => {
            // An older daemon may own the socket without holding our new lock. Only a
            // real socket that refuses connections is stale; a timeout or a permission error
            // is not permission to remove somebody else's path.
            match tokio::time::timeout(Duration::from_secs(1), UnixStream::connect(socket_path))
                .await
            {
                Ok(Err(probe)) if probe.kind() == ErrorKind::ConnectionRefused => {
                    tracing::warn!(path = %socket_path.display(), "removing stale socket");
                    std::fs::remove_file(socket_path)?;
                    UnixListener::bind(socket_path)?
                }
                Ok(Err(probe)) => return Err(probe),
                _ => return Err(e),
            }
        }
        Err(e) => return Err(e),
    };
    std::fs::set_permissions(socket_path, std::fs::Permissions::from_mode(SOCKET_MODE))?;
    Ok((lock, listener))
}

async fn serve(
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    listener: UnixListener,
    socket_path: PathBuf,
) -> std::io::Result<()> {
    tracing::info!(
        path = %socket_path.display(),
        mode = format!("{SOCKET_MODE:o}"),
        model_api = MODEL_API,
        "serving robot IPC"
    );

    loop {
        let (stream, _) = match listener.accept().await {
            Ok(pair) => pair,
            Err(e) => {
                tracing::warn!(error = %e, "accept failed");
                continue;
            }
        };
        let state = Arc::clone(&state);
        let intents = Arc::clone(&intents);
        tokio::spawn(async move {
            if let Err(e) = handle(state, intents, stream).await {
                tracing::debug!(error = %e, "connection ended");
            }
        });
    }
}

async fn handle(
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    stream: UnixStream,
) -> std::io::Result<()> {
    let peer_uid = stream.peer_cred()?.uid();
    let connection_id = format!(
        "{peer_uid}:{}",
        new_servo_session_id().map_err(std::io::Error::other)?
    );
    let _servo_connection_guard = ServoConnectionGuard {
        state: Arc::clone(&state),
        intents: Arc::clone(&intents),
        peer: connection_id.clone(),
    };
    let (read_half, mut write_half) = stream.into_split();
    let mut lines = BufReader::new(read_half).lines();

    // `None` until the client subscribes. Once set, the connection is both a request
    // channel and a state stream, so the loop below waits on whichever speaks first.
    let mut states: Option<tokio::sync::broadcast::Receiver<proto::RobotState>> = None;
    // What to advertise, once `btd` has subscribed. A second stream on the same connection, which
    // is why the read loop selects over a pair of options rather than one receiver.
    let mut beacons: Option<tokio::sync::broadcast::Receiver<proto::ChoraleAdvertise>> = None;
    let mut decimate = Duration::ZERO;
    let mut last_sent: Option<Instant> = None;

    loop {
        // Three things can happen: a request arrives, a state frame is due for a subscriber, or a
        // beacon is due for `btd`. Written as nested selects rather than one, because the two
        // streams are independent options and a client normally has neither.
        let line = match (states.as_mut(), beacons.as_mut()) {
            (None, None) => lines.next_line().await?,
            (None, Some(rx)) => {
                tokio::select! {
                    line = lines.next_line() => line?,
                    received = rx.recv() => {
                        match received {
                            Ok(advertise) => {
                                write_line(
                                    &mut write_half,
                                    &proto::Request::notify(&proto::Call::ChoraleBeaconSet(advertise)),
                                )
                                .await?;
                            }
                            // Lagged: `btd` fell behind on beats. The newest beacon is the only
                            // one worth having — an old beat is a beat that has already passed.
                            Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                                tracing::debug!(dropped = n, "chorale subscriber fell behind");
                            }
                            Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
                        }
                        continue;
                    }
                }
            }
            (Some(rx), beacon_rx) => {
                let mut pending = beacon_rx;
                tokio::select! {
                    line = lines.next_line() => line?,
                    received = async {
                        match pending.as_mut() {
                            Some(rx) => rx.recv().await,
                            // Never resolves, so the select falls to the other arms.
                            None => std::future::pending().await,
                        }
                    } => {
                        match received {
                            Ok(advertise) => {
                                write_line(
                                    &mut write_half,
                                    &proto::Request::notify(&proto::Call::ChoraleBeaconSet(advertise)),
                                )
                                .await?;
                            }
                            Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                                tracing::debug!(dropped = n, "chorale subscriber fell behind");
                            }
                            Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
                        }
                        continue;
                    }
                    received = rx.recv() => {
                        match received {
                            Ok(state) => {
                                // Decimate per subscriber: a dashboard asking for 10 Hz
                                // should not cost what a digital twin asking for 50 does.
                                let due = last_sent
                                    .map(|at| at.elapsed() >= decimate)
                                    .unwrap_or(true);
                                if due {
                                    last_sent = Some(Instant::now());
                                    write_line(&mut write_half, &proto::Request::notify_state(&state))
                                        .await?;
                                }
                            }
                            // Lagged: the client fell behind and lost frames. That is the
                            // designed behaviour — state is advisory and must never apply
                            // backpressure to the control loop — so carry on from the newest.
                            Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                                tracing::debug!(dropped = n, "state subscriber fell behind");
                            }
                            Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
                        }
                        continue;
                    }
                }
            }
        };
        let Some(line) = line else { return Ok(()) };

        if line.trim().is_empty() {
            continue;
        }
        if line.len() > MAX_LINE {
            let response = proto::Response::err(
                None,
                proto::Error::new(proto::code::INVALID_REQUEST, "request too large"),
            );
            write_line(&mut write_half, &response).await?;
            continue;
        }

        let request: proto::Request = match serde_json::from_str(&line) {
            Ok(request) => request,
            Err(e) => {
                let response = proto::Response::err(
                    None,
                    proto::Error::new(proto::code::PARSE_ERROR, e.to_string()),
                );
                write_line(&mut write_half, &response).await?;
                continue;
            }
        };

        let call = request.as_call();

        // Notifications get no reply, per the spec. Continuous intents arrive this way —
        // at 50 Hz a response per message would be pure overhead, and there is nothing
        // useful to say about a velocity that is superseded 20 ms later.
        let Some(id) = request.id.clone() else {
            if let Ok(call) = call {
                apply_notification_with_peer(&state, &intents, &connection_id, &call);
            }
            continue;
        };

        if let Ok(proto::Call::ChoraleSubscribe) = &call {
            // `btd` asking what to put on the air. One connection carries both directions: this
            // stream down, and `chorale.heard` notifications up.
            beacons = Some(state.chorale_tx.subscribe());
        }

        if let Ok(proto::Call::RobotSubscribe(params)) = &call {
            decimate = params
                .hz
                .filter(|hz| *hz > 0)
                .map(|hz| Duration::from_secs_f64(1.0 / hz as f64))
                .unwrap_or(Duration::ZERO);
            // Subscribing again replaces the rate rather than opening a second stream.
            states = Some(state.state_tx.subscribe());
            last_sent = None;
        }

        let response = match call {
            Ok(call) => dispatch_with_peer(&state, &intents, id, &call, Some(&connection_id)),
            Err(e) => proto::Response::err(Some(id), e),
        };
        write_line(&mut write_half, &response).await?;
    }
}

/// Answer one request.
///
/// Synchronous and allocation-light on purpose: these answers must be available even when
/// everything else is broken.
/// Apply a continuous intent. Shared by the notification path and the request path, so a
/// client that sends `robot.move` with an `id` is not silently ignored — the spec permits
/// either, and refusing one because of a framing choice would be a surprise.
fn apply_intent(state: &RobotState, intents: &Intents, call: &proto::Call) -> bool {
    if recovery_motion_input(call) && state.recovery.lock().unwrap().blocks_drive() {
        return false;
    }
    // Notifications have no dispatch response path, so enforce lease arbitration here too.
    if state.servo_session_active.load(Ordering::Acquire)
        && matches!(
            call,
            proto::Call::RobotMove(_)
                | proto::Call::RobotHead(_)
                | proto::Call::RobotPose(_)
                | proto::Call::RobotMouth(_)
                | proto::Call::RobotLook(_)
                | proto::Call::RobotDo(_)
                | proto::Call::RobotSound(_)
        )
    {
        return false;
    }
    match call {
        proto::Call::RobotMove(p) => {
            intents.set_twist([p.vx, p.vy, p.vyaw]);
            true
        }
        proto::Call::RobotHead(p) => {
            intents.set_head([p.neck_pitch, p.head_pitch, p.head_yaw, p.head_roll]);
            true
        }
        proto::Call::RobotPose(p) => {
            intents.set_pose(intents::PoseIntent {
                body: [p.z, p.roll, p.pitch],
                active: p.active,
            });
            true
        }
        proto::Call::RobotMouth(p) => {
            intents.set_mouth(p.open);
            true
        }
        // A beacon `btd` heard. A notification because it is one-way and frequent, and because
        // there is nothing to say back about a beat.
        proto::Call::ChoraleHeard(p) => {
            intents.heard_chorale(p.clone());
            true
        }
        // A skill as a notification: how a client spells "the button is held" — `padd`
        // resends `roulade` every tick to keep a chain alive, and an answer per resend
        // would be pure overhead. The one-shot press stays a request (`dispatch` refuses
        // it with a reason); the loop arbitrates either way.
        proto::Call::RobotDo(p) => {
            queue_skill(state, intents, &p.skill);
            true
        }
        // Same story for the wheee hold, which arrives per tick while the trigger is down.
        proto::Call::RobotSound(p) => {
            intents.request_sound(*p);
            true
        }
        _ => false,
    }
}

/// One phrase for the journal: which of the three things a pending change is.
fn describe_change(change: &intents::PolicyChange) -> String {
    match change {
        intents::PolicyChange::Slot {
            slot,
            path: Some(path),
        } => format!("{slot} <- {}", path.display()),
        intents::PolicyChange::Slot { slot, path: None } => format!("{slot} reset"),
        intents::PolicyChange::ResetAll => "all slots reset".to_owned(),
        intents::PolicyChange::Reload => "reload".to_owned(),
    }
}

/// Is the robot already in the state a `robot.loadPolicy` is asking for?
///
/// `Some(reason)` when the answer is yes and there is nothing to queue. The alternative is a
/// visible ten-second non-event: the robot goes home, reloads seven networks, and comes back to
/// exactly what it was running. `robot.setMode` has treated "already in that mode" as an
/// acceptance since it existed, and for the same reason — the caller asked for a state and that
/// state is what they have.
///
/// **A slot carrying an error is never already-done, whatever its path says.** An override that
/// failed at boot has been dropped in memory, so the slot reads as not-overridden and running the
/// default — which looks exactly like a slot that was never touched. Resetting it is how the
/// error and the config line that caused it get cleared, so that request has to go through.
fn already_loaded(
    state: &RobotState,
    slot: Option<Slot>,
    path: Option<&std::path::Path>,
) -> Option<String> {
    let slots = state.policy_slots.load();
    let settled = |reported: &proto::PolicySlot| -> bool {
        if reported.error.is_some() {
            return false;
        }
        match path {
            Some(path) => reported.path.as_deref() == Some(path.display().to_string().as_str()),
            None => !reported.overridden,
        }
    };

    match slot {
        Some(slot) => {
            let reported = slots.iter().find(|s| s.slot == slot.as_str())?;
            settled(reported).then(|| match path {
                Some(path) => format!("{slot} is already running {}", path.display()),
                None => format!("{slot} is already this robot's own policy"),
            })
        }
        None => slots
            .iter()
            .all(settled)
            .then(|| "every slot is already this robot's own policy".to_owned()),
    }
}

/// Validate a `robot.loadPolicy` and, if it holds up, queue it for the loop.
///
/// **The file is opened here**, on the IPC runtime rather than the control thread. The swap
/// itself happens at the home pose seconds later, so without this the answer to
/// `robotctl policy load walk some-51d-thing.onnx` would be "accepted" followed by a robot that
/// did not change, and the reason would be a journal line. Validating first turns that into
/// `observation width is 51, expected 61` before the caller's command returns.
///
/// It is not a guarantee — the file can still be replaced between here and the home pose — which
/// is why the loop keeps the controller it has when the real load fails.
/// Every skill this robot has, as the table a client edits and sends back.
///
/// Read from the config file rather than from the running snapshot, because the two answer
/// different questions: the snapshot says what is *loaded*, and this says what is *configured* —
/// which is what an editor needs, including an entry whose file has gone missing.
///
/// `built_in` carries the two names `robot.do` answers to that are not table entries at all:
/// `ground_pick` writes a scripted phase and `sit_toggle` is latched. A client offering "what can
/// this robot do" needs both lists, and would otherwise conclude those two do not exist.
fn skills_report(state: &RobotState) -> proto::SkillsResult {
    let configured = params::Params::load(&state.config_path, false)
        .map(|p| p.policy.clone())
        .unwrap_or_default();
    let overridden: std::collections::HashSet<String> =
        configured.skills.iter().map(|s| s.name.clone()).collect();

    let names = state.policies.load();
    proto::SkillsResult {
        skills: configured
            .resolved_skills()
            .iter()
            .map(|skill| proto::SkillParams {
                name: skill.name.clone(),
                path: skill.path.as_ref().map(|p| p.display().to_string()),
                duration: Some(skill.duration),
                command: Some(skill.command),
                unwind: Some(skill.unwind),
                unwind_s: Some(skill.unwind_s),
                chain: Some(skill.chain),
                action_scale: skill.params.action_scale,
                gain_ratio: skill.params.gain_ratio,
                overridden: overridden.contains(&skill.name),
            })
            .collect(),
        built_in: ["ground_pick", "sit_toggle"]
            .into_iter()
            .filter(|name| {
                names.skills.iter().all(|s| s != name)
                    && match *name {
                        "ground_pick" => names.ground_pick.is_some(),
                        _ => names.sitstand.is_some(),
                    }
            })
            .map(str::to_owned)
            .collect(),
    }
}

/// Add a skill, or change one.
///
/// **Written to the config file and reloaded here**, so one call is the whole operation. The
/// alternative was a client writing and then remembering to call `robot.reloadPolicies`, and a
/// client that forgot would leave a robot whose file and behaviour disagree until the next
/// restart — the exact state `robotctl policy load` exists to reconcile.
///
/// The reload is what checks the policy: it opens the file and refuses the shape, reporting the
/// slot as degraded rather than taking the robot down. So this validates what it cheaply can —
/// a name, a length, a path that exists — and leaves the network to the loader.
fn set_skill_request(
    p: &proto::SkillParams,
    state: &RobotState,
    intents: &Intents,
) -> proto::IntentResult {
    if p.name.trim().is_empty() {
        return proto::IntentResult::refused(
            "a skill needs a name; it is what `robot.do` asks for",
        );
    }
    // The two the daemon drives itself. Checked here so the refusal arrives before the file is
    // read and the answer names the caller's own request; `edit::set_skill` refuses the same
    // names for whoever comes the other way, which is the writer `robotctl policy add` uses.
    if params::DAEMON_OWNED_SKILLS.contains(&p.name.as_str()) {
        return proto::IntentResult::refused(format!(
            "{} is driven by the robot itself and cannot be a table entry",
            p.name
        ));
    }

    // An existing entry supplies whatever this call leaves out, so a client may send one field.
    let existing = params::Params::load(&state.config_path, false)
        .ok()
        .and_then(|params| {
            params
                .policy
                .resolved_skills()
                .into_iter()
                .find(|s| s.name == p.name)
        });

    let duration = match p.duration.or(existing.as_ref().map(|s| s.duration)) {
        Some(duration) if duration > 0.0 => duration,
        Some(_) => {
            return proto::IntentResult::refused("a skill's duration must be more than zero");
        }
        None => {
            return proto::IntentResult::refused(format!(
                "{:?} is new here, so it needs a duration — how long it runs, in seconds",
                p.name
            ));
        }
    };

    let path = match &p.path {
        Some(path) => Some(std::path::PathBuf::from(path)),
        None => existing.as_ref().and_then(|s| s.path.clone()),
    };
    // **Through the same gate `robot.loadPolicy` puts a slot's file through**, and for a sharper
    // reason here: a skill is not one of `Slot::ALL`, so the startup check that drops an
    // unloadable *slot* override never looks at it. Without this, a skill pointed at something
    // that is not a policy is accepted, the reload it triggers fails building the controller,
    // the robot keeps what it had, and the only trace is a log line — the caller is told the
    // skill was added and finds out by pressing the button.
    if let Some(path) = &path
        && !params::is_none_sentinel(path)
    {
        if !path.exists() {
            return proto::IntentResult::refused(format!("no such file: {}", path.display()));
        }
        // Only when the error is about the *file*. A board with no ONNX runtime cannot validate
        // anything, and refusing a config edit on those grounds would send somebody to replace a
        // policy that is fine — the same distinction `drop_unloadable_overrides` draws at
        // startup, and what `PolicyError::path` exists for.
        if let Err(e) = duck_control::policy::validate(path)
            && e.path().is_some()
        {
            return proto::IntentResult::refused(e.to_string());
        }
    }

    let skill = params::SkillDef {
        name: p.name.clone(),
        path,
        duration,
        command: p
            .command
            .or(existing.as_ref().map(|s| s.command))
            .unwrap_or_default(),
        unwind: p
            .unwind
            .or(existing.as_ref().map(|s| s.unwind))
            .unwrap_or_default(),
        unwind_s: p
            .unwind_s
            .or(existing.as_ref().map(|s| s.unwind_s))
            .unwrap_or(0.0),
        chain: p
            .chain
            .or(existing.as_ref().map(|s| s.chain))
            .unwrap_or(false),
        params: params::SkillOverrides {
            action_scale: p
                .action_scale
                .or(existing.as_ref().and_then(|s| s.params.action_scale)),
            gain_ratio: p
                .gain_ratio
                .or(existing.as_ref().and_then(|s| s.params.gain_ratio)),
        },
    };

    if let Err(e) = params::edit::set_skill(&state.config_path, &skill) {
        return proto::IntentResult::refused(e);
    }
    intents.request_policy_change(intents::PolicyChange::Reload);
    proto::IntentResult::accepted()
}

/// Take a skill out of the table.
///
/// A skill this robot's release ships comes back when the override is removed, which is why this
/// says which happened rather than only that it worked.
fn remove_skill_request(
    p: &proto::SkillNameParams,
    state: &RobotState,
    intents: &Intents,
) -> proto::IntentResult {
    match params::edit::remove_skill(&state.config_path, &p.name) {
        Ok(false) => {
            proto::IntentResult::already(format!("no configured skill called {:?}", p.name))
        }
        Err(e) => proto::IntentResult::refused(e),
        Ok(true) => {
            intents.request_policy_change(intents::PolicyChange::Reload);
            proto::IntentResult::accepted()
        }
    }
}

/// What each bindable pad button runs, with the two things a client cannot work out alone.
///
/// `overridden` saves it knowing the defaults, and `error` names a binding that will do nothing
/// when pressed — a skill somebody removed, or a name typed wrong before this daemon could check
/// it. Pressing the button is otherwise the only way to discover that, and a button that silently
/// does nothing reads as a broken robot rather than a stale config.
// An executed operation invalidates this tick's sample even if its lease already ended.
fn maintenance_blocks_control(lease_active: bool, command_executed: bool) -> bool {
    lease_active || command_executed
}

/// Keep the trial robot at the home target after the ramp until measured feedback confirms it.
fn trial_home_confirmation_target(
    trial: bool,
    bringup: Bringup,
    now: Instant,
    confirmed_samples: u32,
) -> Option<[f64; duck_control::NUM_JOINTS]> {
    let Bringup::Homing { since, .. } = bringup else {
        return None;
    };
    (trial && now.duration_since(since) >= HOME_RAMP && confirmed_samples < 3)
        .then_some(DEFAULT_POSITION)
}

fn pad_bindings_report(config: &std::path::Path, state: &RobotState) -> proto::PadBindingsResult {
    let bindings = params::edit::pad_bindings(config).unwrap_or_default();
    let defaults = params::PadParams::default();
    let known = do_names(&state.policies.load());

    proto::PadBindingsResult {
        bindings: params::PadParams::BUTTONS
            .iter()
            .filter_map(|button| {
                let skill = bindings.skill(button)?;
                Some(proto::PadBinding {
                    button: (*button).to_owned(),
                    skill: skill.to_owned(),
                    overridden: Some(skill) != defaults.skill(button),
                    // An empty binding is a button switched off on purpose, not a fault.
                    error: (!skill.is_empty() && !known.iter().any(|s| s == skill))
                        .then(|| format!("this robot has no skill called {skill:?}")),
                })
            })
            .collect(),
    }
}

/// Put a skill on a button, or clear it.
///
/// **Written to the config file, because there is nowhere else it could go.** `padd` re-reads
/// `[pad]` every second, so a binding held in memory here would be reverted before the caller let
/// go of the phone. That also means this needs no reload call and no restart: the change is live
/// within a second of the write.
///
/// The name is checked against the skills this robot has, which is the reason this call is served
/// here rather than beside the rest of `pad.*` in `configd`. A refusal naming the real skills is
/// worth much more than a button that turns out to do nothing.
fn bind_pad_request(p: &proto::PadBindParams, state: &RobotState) -> proto::IntentResult {
    let defaults = params::PadParams::default();
    if defaults.skill(&p.button).is_none() {
        return proto::IntentResult::refused(format!(
            "no bindable button called {:?}; expected one of {}",
            p.button,
            params::PadParams::names()
        ));
    }

    // Absent is "put it back", exactly as an absent path is for `robot.loadPolicy`.
    let wanted = match p.skill.as_deref() {
        Some(skill) => skill,
        None => defaults.skill(&p.button).unwrap_or_default(),
    };

    if !wanted.is_empty() {
        let known = do_names(&state.policies.load());
        if !known.iter().any(|s| s == wanted) {
            return proto::IntentResult::refused(format!(
                "this robot has no skill called {wanted:?} — it has {}",
                if known.is_empty() {
                    "none".to_owned()
                } else {
                    known.join(", ")
                }
            ));
        }
    }

    let current = params::edit::pad_bindings(&state.config_path).unwrap_or_default();
    if current.skill(&p.button) == Some(wanted) {
        return proto::IntentResult::already(format!("{} already runs {wanted:?}", p.button));
    }

    match params::edit::bind_pad(&state.config_path, &p.button, wanted) {
        Ok(()) => proto::IntentResult::accepted(),
        Err(e) => proto::IntentResult::refused(e),
    }
}

fn load_policy_request(
    p: &proto::LoadPolicyParams,
    state: &RobotState,
    intents: &Intents,
) -> proto::IntentResult {
    // The one combination the wire type allows and nothing means: there is no such thing as
    // loading one file into every slot.
    if p.slot.is_none() && p.path.is_some() {
        return proto::IntentResult::refused(
            "a path needs a slot; omit both to reset every slot to its default",
        );
    }

    let slot = match p.slot.as_deref() {
        None => None,
        Some(name) => match Slot::parse(name) {
            Some(slot) => Some(slot),
            None => {
                return proto::IntentResult::refused(format!(
                    "no policy slot named {name:?}; expected one of {}",
                    Slot::names()
                ));
            }
        },
    };

    // Writing an override a disabled loop will never read is a config edit that silently does
    // nothing, which is the failure `robotctl policy load` exists to remove.
    if !state.policy_enabled {
        return proto::IntentResult::refused(
            "policies are disabled on this robot; set [policy] enabled = true first",
        );
    }

    let path = match p.path.as_deref() {
        None => None,
        // The literal that turns a slot off, exactly as `[policy] <slot> = "none"` does. It names
        // no file, so there is nothing to make absolute and nothing to open — and it has to be
        // reachable from here, because the one published community policy that needs a slot
        // disabled is the reason a person would ever want to.
        Some(path) if params::is_none_sentinel(std::path::Path::new(path)) => {
            match slot {
                None => {
                    return proto::IntentResult::refused(
                        "a slot to disable, or omit both to reset",
                    );
                }
                // The one slot that cannot be empty: a robot with no walking network has nothing
                // to run, and every other slot resolving to it is what makes the rest optional.
                // Refused here rather than left to the config layer, which now falls back
                // instead of honouring it — a request that would be quietly ignored is worse
                // than one that is answered.
                Some(Slot::Walk) => {
                    return proto::IntentResult::refused(
                        "the walking policy cannot be switched off — it is what every other \
                         slot falls back to. `policy reset walk` returns it to this robot's own",
                    );
                }
                Some(_) => {}
            }
            Some(PathBuf::from("none"))
        }
        Some(path) => {
            let path = PathBuf::from(path);
            // `robotd`'s working directory is not the caller's, so a relative path would name a
            // different file at each end — a refusal is better than loading the wrong one.
            if !path.is_absolute() {
                return proto::IntentResult::refused(format!(
                    "{} is not an absolute path",
                    path.display()
                ));
            }
            if let Err(e) = duck_control::policy::validate(&path) {
                return proto::IntentResult::refused(e.to_string());
            }
            Some(path)
        }
    };

    // **Written down before it is asked for.** A slot is a config key and nothing else, so a
    // load the file does not record is one the next restart undoes — which is the ephemeral
    // "try it until reboot" mode §3 of the policy-channel design considered and rejected. It
    // was that mode by accident for as long as `robotctl` wrote the file and the method did
    // not, which made `policy load` and `robot.loadPolicy` the same words with different
    // durability depending on who asked.
    //
    // Before the request rather than after, because the write is the half that can still
    // refuse: a file this daemon cannot write is a refusal the caller can act on, where a
    // robot that swapped and then failed to record it is a surprise saved up for the next boot.
    let slots = match slot {
        Some(slot) => vec![slot],
        None => Slot::ALL.to_vec(),
    };
    let recorded = match params::edit::set_slots(&state.config_path, &slots, path.as_deref()) {
        Ok(recorded) => recorded,
        Err(e) => return proto::IntentResult::refused(e),
    };

    // Last, because it is the only check that needs the file to have been resolved and found
    // valid: "already running this" is a claim about a policy that exists.
    if let Some(reason) = already_loaded(state, slot, path.as_deref()) {
        tracing::info!(reason, recorded, "policy load: nothing to do");
        // A robot already running it whose file said otherwise is not a robot with nothing to
        // do — the file has just stopped disagreeing, and the caller is the only one who can
        // see that this is why their next reboot will behave differently.
        return proto::IntentResult::already(match recorded {
            true => format!("{reason}; {} now says so too", state.config_path.display()),
            false => reason,
        });
    }

    intents.request_policy_change(match slot {
        Some(slot) => intents::PolicyChange::Slot { slot, path },
        None => intents::PolicyChange::ResetAll,
    });
    proto::IntentResult::accepted()
}

/// Turn a skill name into a request the loop will see, or `false` if this robot has no such
/// skill.
///
/// The two that are not in the configurable list keep their names: `ground_pick` writes a
/// scripted phase rather than a constant, and `sit_toggle` is latched and is driven internally
/// by the shutdown sit and the seated-boot rise as well as by a button. Everything else is an
/// index into what config says this robot can do.
///
/// One load of the published names for the whole decision: they are the *current* mode's, and
/// reading them twice could straddle a mode switch.
/// Every name `robot.do` answers to on this robot, in the order [`queue_skill`] tries them.
///
/// **`policies.skills` is not that list**, and the difference is a real trap: `ground_pick` and
/// `sit_toggle` are driven by their own arm of the cascade rather than being config entries, so
/// they are absent from it while being perfectly good things to ask for. A caller validating a
/// skill name against `skills` alone rejects two of the five the pad ships bound to — which is
/// exactly what `pad.bindings` did until a test caught it.
///
/// Both are conditional on the policy behind them being loaded, because a robot whose `sitstand`
/// slot is switched off genuinely cannot sit.
fn do_names(policies: &PolicyNames) -> Vec<String> {
    let mut names: Vec<String> = Vec::new();
    if policies.ground_pick.is_some() {
        names.push("ground_pick".to_owned());
    }
    if policies.sitstand.is_some() {
        names.push("sit_toggle".to_owned());
    }
    names.extend(policies.skills.iter().cloned());
    names
}

fn queue_skill(state: &RobotState, intents: &Intents, skill: &str) -> bool {
    let policies = state.policies.load();
    match skill {
        "ground_pick" if policies.ground_pick.is_some() => {
            intents.request_ground_pick();
            true
        }
        "sit_toggle" if policies.sitstand.is_some() => {
            intents.request_sit_toggle();
            true
        }
        name => match policies.skills.iter().position(|s| s == name) {
            Some(index) => {
                intents.request_skill(index);
                true
            }
            None => false,
        },
    }
}

/// Protocol selection edits startup configuration only; never sends trial packets on the bus.
fn servo_protocol_request(p: &proto::ServoProtocolParams, state: &RobotState) -> serde_json::Value {
    servo_protocol_request_with_restart(p, state, || {
        std::thread::spawn(|| {
            std::thread::sleep(Duration::from_millis(300));
            match std::process::Command::new("systemctl")
                .args(["--no-block", "restart", "robotd.service"])
                .status()
            {
                Ok(status) if status.success() => {}
                result => tracing::error!(?result, "cannot restart robotd to apply servo protocol"),
            }
        });
    })
}

fn servo_protocol_request_with_restart(
    p: &proto::ServoProtocolParams,
    state: &RobotState,
    restart: impl FnOnce(),
) -> serde_json::Value {
    let refused = |reason: String| serde_json::json!({"accepted": false, "reason": reason});
    let load = || Params::load(&state.config_path, false).map_err(|e| e.to_string());
    let name = |protocol| match protocol {
        params::BusProtocol::FeetechSts => "feetech-sts",
        params::BusProtocol::Dynamixel2 => "dynamixel2",
    };
    let parsed = match load() {
        Ok(p) => p,
        Err(e) => return refused(e),
    };
    if let proto::ServoProtocolParams::Restart {
        expected,
        instance_id,
        confirmed,
        supported,
    } = p
    {
        if !confirmed || !supported {
            return refused(
                "confirm mechanical support and disconnected servo power before restarting".into(),
            );
        }
        if expected != name(parsed.bus.protocol) || instance_id != &state.imu_runtime.instance_id {
            return refused(
                "protocol or robotd instance changed; refresh before restarting".into(),
            );
        }
        if parsed.bus.protocol == state.servo_protocol {
            return refused("no pending servo protocol to apply".into());
        }
        let safe = state.safe_to_restart();
        if !safe.safe {
            return refused(safe.reason.unwrap_or_else(|| "robotd is busy".into()));
        }
        if state
            .driver_session
            .lock()
            .map_or(true, |session| session.owner.is_some())
            || state.moving.load(Ordering::Relaxed)
            || !state.protocol_restart_relaxed.load(Ordering::Acquire)
            || state.execution.load().as_ref().is_some_and(|execution| {
                execution.policy_enabled
                    || execution.state != "limp"
                    || execution
                        .driver
                        .as_ref()
                        .is_some_and(|d| d.armed || d.restore_pending)
            })
            || (state.started.elapsed().as_micros() as u64)
                .saturating_sub(state.last_tick_us.load(Ordering::Relaxed))
                > 250_000
        {
            return refused(
                "exit driving, relax and wait for fresh torque-OFF state before restarting".into(),
            );
        }
        restart();
        return serde_json::json!({"accepted": true, "schema": "zelux.servo-protocol/v1", "restart_requested": true});
    }
    if let proto::ServoProtocolParams::Save {
        protocol,
        expected,
        confirmed,
    } = p
    {
        if !confirmed {
            return refused("operator confirmation is required".into());
        }
        let safe = state.safe_to_restart();
        if !safe.safe {
            return refused(safe.reason.unwrap_or_else(|| "robotd is busy".into()));
        }
        if state
            .driver_session
            .lock()
            .map_or(true, |session| session.owner.is_some())
            || state
                .execution
                .load()
                .as_ref()
                .is_some_and(|execution| execution.policy_enabled)
            || state.moving.load(Ordering::Relaxed)
        {
            return refused("exit driving and stop policy before saving servo protocol".into());
        }
        if let Err(e) = params::edit::set_servo_protocol(&state.config_path, protocol, expected) {
            return refused(e);
        }
    }
    let saved = match load() {
        Ok(p) => p,
        Err(e) => return refused(e),
    };
    let options = saved.servo_protocol_options(&state.config_path);
    let requires_feetech = options
        .iter()
        .any(|o| o.value == params::BusProtocol::Dynamixel2 && o.disabled);
    serde_json::json!({"accepted": true, "schema": "zelux.servo-protocol/v1",
        "instance_id": state.imu_runtime.instance_id, "restart_supported": true,
        "runtime": name(state.servo_protocol), "saved": name(saved.bus.protocol),
        "pending_restart": saved.bus.protocol != state.servo_protocol,
        "options": options,
        "maintenance_supported": state.servo_protocol == params::BusProtocol::FeetechSts,
        "requires_feetech": requires_feetech,
        "note": "仅保存；不在线切换、不自动重启、不写舵机寄存器。Dynamixel 寄存器维护尚不受 Studio 适配器支持。"})
}

/// Handle persistent servo software directions, without changing an active control loop.
/// The Agent deliberately has a read-only filesystem view of /etc/robot.
fn servo_directions_request(
    p: &proto::ServoDirectionsParams,
    state: &RobotState,
) -> serde_json::Value {
    use proto::ServoDirectionsParams;
    const IDS: [u8; 15] = [20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14];
    let refused = |reason: String| serde_json::json!({"accepted": false, "reason": reason});
    let parsed = match params::Params::load(&state.config_path, false) {
        Ok(parsed) => parsed,
        Err(error) => {
            return refused(format!(
                "cannot read servo direction configuration: {error}"
            ));
        }
    };
    if parsed.bus.protocol != params::BusProtocol::FeetechSts
        || state.servo_protocol != params::BusProtocol::FeetechSts
    {
        return refused("software direction configuration requires feetech-sts".into());
    }
    if parsed.bus.feetech.directions.len() != IDS.len()
        || parsed
            .bus
            .feetech
            .directions
            .iter()
            .any(|direction| !matches!(direction, -1 | 1))
    {
        return refused("invalid saved software directions".into());
    }
    if !matches!(p, ServoDirectionsParams::Status {}) && state.imu_simulated.load(Ordering::Relaxed)
    {
        return refused("simulated robotd cannot modify hardware configuration".into());
    }
    match p {
        ServoDirectionsParams::Status {} => {}
        ServoDirectionsParams::MirrorLegs {
            mirrored,
            expected_mirrored,
            expected,
            confirmed,
        } => {
            if !confirmed {
                return refused("operator confirmation is required".into());
            }
            if let Err(reason) = mapping_change_allowed(state) {
                return refused(reason);
            }
            if let Err(reason) = params::edit::set_leg_id_mapping(
                &state.config_path,
                *mirrored,
                *expected_mirrored,
                expected,
            ) {
                return refused(reason);
            }
            state
                .leg_mapping_pending
                .store(*mirrored != state.leg_ids_mirrored, Ordering::Release);
        }
        ServoDirectionsParams::Save {
            servo_id,
            direction,
            expected,
            confirmed,
        } => {
            if !confirmed {
                return refused("operator confirmation is required".into());
            }
            let Some(index) = IDS.iter().position(|id| id == servo_id) else {
                return refused("unknown servo ID".into());
            };
            if let Err(reason) =
                params::edit::set_servo_direction(&state.config_path, index, *direction, expected)
            {
                return refused(reason);
            }
        }
        ServoDirectionsParams::Restart {
            expected,
            confirmed,
            expected_leg_ids_mirrored,
        } => {
            if !confirmed {
                return refused("operator confirmation is required".into());
            }
            if &parsed.bus.feetech.directions != expected {
                return refused("servo directions changed; refresh before restarting".into());
            }
            if expected_leg_ids_mirrored
                .is_some_and(|expected| expected != parsed.bus.feetech.leg_ids_mirrored)
            {
                return refused("leg ID mapping changed; refresh before restarting".into());
            }
            if parsed.bus.feetech.leg_ids_mirrored != state.leg_ids_mirrored {
                if expected_leg_ids_mirrored.is_none() {
                    return refused("pending leg mapping must be explicitly confirmed".into());
                }
                if let Err(reason) = mapping_change_allowed(state) {
                    return refused(reason);
                }
            }
            if parsed.bus.feetech.directions == state.servo_directions
                && parsed.bus.feetech.leg_ids_mirrored == state.leg_ids_mirrored
            {
                return refused("no pending servo directions to apply".into());
            }
            let safe = state.safe_to_restart();
            if !safe.safe {
                return refused(
                    safe.reason
                        .unwrap_or_else(|| "robotd is not safe to restart".into()),
                );
            }
            std::thread::spawn(|| {
                std::thread::sleep(Duration::from_millis(300));
                if let Err(error) = std::process::Command::new("systemctl")
                    .args(["--no-block", "restart", "robotd.service"])
                    .status()
                    .and_then(|status| {
                        if status.success() {
                            Ok(())
                        } else {
                            Err(std::io::Error::other("systemd refused robotd restart"))
                        }
                    })
                {
                    tracing::error!(%error, "cannot restart robotd to apply servo directions");
                }
            });
            return serde_json::json!({"accepted": true, "restart_requested": true});
        }
    }
    let saved_config = match params::Params::load(&state.config_path, false) {
        Ok(parsed) => parsed.bus.feetech,
        Err(error) => return refused(format!("cannot confirm saved servo directions: {error}")),
    };
    let saved = saved_config.directions;
    let mapping_safety = mapping_change_allowed(state);
    serde_json::json!({"accepted": true, "schema": "zelux.servo-directions/v1",
        "instance_id": state.imu_runtime.instance_id,
        "ids": IDS, "saved": saved, "runtime": state.servo_directions,
        "mapping_change_safe": mapping_safety.is_ok(),
        "mapping_change_reason": mapping_safety.err(),
        "leg_mapping": {"saved": saved_config.leg_ids_mirrored, "runtime": state.leg_ids_mirrored,
            "joint_ids": duck_control::model::joint_ids(state.leg_ids_mirrored)},
        "pending_restart": saved != state.servo_directions || saved_config.leg_ids_mirrored != state.leg_ids_mirrored})
}

fn mapping_change_allowed(state: &RobotState) -> Result<(), String> {
    let safe = state.safe_to_restart();
    if !safe.safe {
        return Err(safe.reason.unwrap_or_else(|| "robotd is busy".into()));
    }
    if state
        .driver_session
        .lock()
        .map_err(|_| "driver session lock poisoned")?
        .owner
        .is_some()
    {
        return Err("exit driving before changing leg ID mapping".into());
    }
    // All profiles acknowledge an explicit relax through this latch. ExecutionHealth
    // is trial-profile telemetry, not a prerequisite for configuring a new robot.
    // Never infer torque OFF merely from absent telemetry or an unloaded policy.
    if !state.protocol_restart_relaxed.load(Ordering::Acquire) {
        return Err("confirmed torque OFF required; relax first".into());
    }
    if state.moving.load(Ordering::Relaxed) {
        return Err("stop driving before changing leg ID mapping".into());
    }
    if (state.started.elapsed().as_micros() as u64)
        .saturating_sub(state.last_tick_us.load(Ordering::Relaxed))
        > 250_000
    {
        return Err(
            "fresh control-loop confirmation required before changing leg ID mapping".into(),
        );
    }
    if state.execution.load_full().is_some_and(|execution| {
        execution.policy_enabled
            || execution.state != "limp"
            || execution.fault.is_some()
            || execution
                .driver
                .as_ref()
                .is_none_or(|d| d.armed || d.restore_pending)
    }) {
        return Err("stop driving and confirm torque OFF before changing leg ID mapping".into());
    }
    Ok(())
}

#[cfg(test)]
mod servo_direction_tests {
    use super::*;
    #[test]
    fn mapping_without_trial_telemetry_requires_completed_relax_and_fresh_idle_loop() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        let mut config = Params::default();
        config.bus.protocol = params::BusProtocol::FeetechSts;
        std::fs::write(&path, toml::to_string(&config).unwrap()).unwrap();
        let state = RobotState::new(&config, &path, false, false);
        state.imu_simulated.store(false, Ordering::Relaxed);
        assert!(state.execution.load_full().is_none());
        let status = || servo_directions_request(&proto::ServoDirectionsParams::Status {}, &state);
        assert_eq!(status()["mapping_change_safe"], false);
        assert!(
            status()["mapping_change_reason"]
                .as_str()
                .unwrap()
                .contains("relax")
        );
        state
            .protocol_restart_relaxed
            .store(true, Ordering::Release);
        assert_eq!(status()["mapping_change_safe"], true);
        assert!(status()["mapping_change_reason"].is_null());
        state.servo_session_active.store(true, Ordering::Release);
        assert!(mapping_change_allowed(&state).is_err());
        state.servo_session_active.store(false, Ordering::Release);
        state.driver_session.lock().unwrap().owner = Some("driver".into());
        assert!(mapping_change_allowed(&state).is_err());
        state.driver_session.lock().unwrap().owner = None;
        state.moving.store(true, Ordering::Relaxed);
        state.fallen.store(true, Ordering::Relaxed);
        assert!(mapping_change_allowed(&state).is_err());
        state.moving.store(false, Ordering::Relaxed);
        state.last_tick_us.store(
            (state.started.elapsed().as_micros() as u64) + 1,
            Ordering::Relaxed,
        );
        let result = servo_directions_request(
            &proto::ServoDirectionsParams::MirrorLegs {
                mirrored: true,
                expected_mirrored: false,
                expected: config.bus.feetech.directions.clone(),
                confirmed: true,
            },
            &state,
        );
        assert_eq!(result["accepted"], true);
        assert!(
            Params::load(&path, false)
                .unwrap()
                .bus
                .feetech
                .leg_ids_mirrored
        );
        let mut stale = RobotState::new(&config, &path, false, false);
        stale.started = Instant::now() - Duration::from_secs(1);
        stale
            .protocol_restart_relaxed
            .store(true, Ordering::Release);
        assert!(
            mapping_change_allowed(&stale)
                .unwrap_err()
                .contains("fresh")
        );
    }
    #[test]
    fn protocol_restart_requires_confirmation_revision_and_completed_relax() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        let mut config = Params::default();
        config.bus.protocol = params::BusProtocol::FeetechSts;
        std::fs::write(&path, toml::to_string(&config).unwrap()).unwrap();
        let state = RobotState::new(&config, &path, false, false);
        let request = |expected: &str, confirmed, supported| proto::ServoProtocolParams::Restart {
            expected: expected.into(),
            instance_id: state.imu_runtime.instance_id.clone(),
            confirmed,
            supported,
        };
        let called = std::cell::Cell::new(false);
        let run = |p: &proto::ServoProtocolParams| {
            servo_protocol_request_with_restart(p, &state, || called.set(true))
        };
        assert_eq!(
            run(&request("feetech-sts", true, true))["accepted"],
            false,
            "no pending change"
        );
        params::edit::set_servo_protocol(&path, "dynamixel2", "feetech-sts").unwrap();
        for p in [
            request("dynamixel2", false, true),
            request("dynamixel2", true, false),
            request("feetech-sts", true, true),
        ] {
            assert_eq!(run(&p)["accepted"], false);
        }
        assert_eq!(
            run(&request("dynamixel2", true, true))["accepted"],
            false,
            "no completed relax"
        );
        state
            .protocol_restart_relaxed
            .store(true, Ordering::Release);
        state.servo_session_active.store(true, Ordering::Release);
        assert_eq!(run(&request("dynamixel2", true, true))["accepted"], false);
        state.servo_session_active.store(false, Ordering::Release);
        state.moving.store(true, Ordering::Relaxed);
        assert_eq!(run(&request("dynamixel2", true, true))["accepted"], false);
        state.moving.store(false, Ordering::Relaxed);
        let stale = proto::ServoProtocolParams::Restart {
            expected: "dynamixel2".into(),
            instance_id: "stale".into(),
            confirmed: true,
            supported: true,
        };
        assert_eq!(run(&stale)["accepted"], false);
        assert!(!called.get());
        assert_eq!(
            run(&request("dynamixel2", true, true))["restart_requested"],
            true
        );
        assert!(called.get());
        assert_eq!(
            state.servo_protocol,
            params::BusProtocol::FeetechSts,
            "request does not hot-switch"
        );
    }
    #[test]
    fn protocol_status_and_save_do_not_change_active_bus() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        let mut config = Params::default();
        config.bus.protocol = params::BusProtocol::FeetechSts;
        std::fs::write(&path, toml::to_string(&config).unwrap()).unwrap();
        let state = RobotState::new(&config, &path, false, false);
        let request = |confirmed| proto::ServoProtocolParams::Save {
            protocol: "dynamixel2".into(),
            expected: "feetech-sts".into(),
            confirmed,
        };
        assert_eq!(
            servo_protocol_request(&request(false), &state)["accepted"],
            false
        );
        let saved = servo_protocol_request(&request(true), &state);
        assert_eq!(saved["accepted"], true);
        assert_eq!(saved["runtime"], "feetech-sts");
        assert_eq!(saved["saved"], "dynamixel2");
        assert_eq!(saved["pending_restart"], true);
        assert_eq!(
            servo_protocol_request(&request(true), &state)["accepted"],
            false
        );
        state.servo_session_active.store(true, Ordering::Release);
        let back = proto::ServoProtocolParams::Save {
            protocol: "feetech-sts".into(),
            expected: "dynamixel2".into(),
            confirmed: true,
        };
        assert_eq!(servo_protocol_request(&back, &state)["accepted"], false);
    }
    #[test]
    fn leg_mapping_is_revision_checked_persistent_and_requires_confirmed_relax() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        let mut params = Params::default();
        params.bus.imu.source = params::ImuSourceKind::Embedded;
        params.bus.protocol = params::BusProtocol::FeetechSts;
        params.bus.feetech.directions[0] = -1;
        std::fs::write(&path, toml::to_string(&params).unwrap()).unwrap();
        let state = RobotState::new(&params, &path, false, false);
        state.imu_simulated.store(false, Ordering::Relaxed);
        let expected = params.bus.feetech.directions.clone();
        let mirror = proto::ServoDirectionsParams::MirrorLegs {
            mirrored: true,
            expected_mirrored: false,
            expected: expected.clone(),
            confirmed: true,
        };
        assert_eq!(servo_directions_request(&mirror, &state)["accepted"], false);
        let execution = serde_json::from_value(serde_json::json!({
            "profile": "hd1910-walk-v2", "policy_enabled": false, "state": "limp", "fault": null,
            "action_scale": 1.0, "head_lowpass": 0.5, "legs_lowpass": 0.7,
            "driver": {"contract": "hd1910-native-ram-v1", "speed_steps_per_count": 50.0,
                "armed": false, "restore_pending": false, "required_p_register": 50,
                "required_p": 5, "required_d": 0, "required_torque_limit": 1000},
            "battery_raw_v": null, "battery_age_ms": null
        }))
        .unwrap();
        state.execution.store(Some(Arc::new(execution)));
        assert_eq!(
            servo_directions_request(&mirror, &state)["accepted"],
            false,
            "limp telemetry alone is not a completed relax"
        );
        state
            .protocol_restart_relaxed
            .store(true, Ordering::Release);
        let saved = servo_directions_request(&mirror, &state);
        assert_eq!(saved["accepted"], true);
        assert_eq!(saved["leg_mapping"]["runtime"], false);
        assert_eq!(saved["leg_mapping"]["saved"], true);
        assert_eq!(saved["pending_restart"], true);
        assert!(state.leg_mapping_pending.load(Ordering::Acquire));
        assert_eq!(
            servo_directions_request(&mirror, &state)["accepted"],
            false,
            "stale toggle cannot silently toggle again"
        );
        let loaded = Params::load(&path, false).unwrap();
        assert!(loaded.bus.feetech.leg_ids_mirrored);
        assert_eq!(
            loaded.bus.feetech.directions, expected,
            "directions stay with physical IDs"
        );
        let restarted = RobotState::new(&loaded, &path, false, false);
        let status = servo_directions_request(&proto::ServoDirectionsParams::Status {}, &restarted);
        assert_eq!(status["leg_mapping"]["runtime"], true);
        assert_eq!(status["pending_restart"], false);
        assert!(
            status["leg_mapping"]["joint_ids"]
                .as_array()
                .unwrap()
                .starts_with(&[serde_json::json!(10), serde_json::json!(11)])
        );
        assert!(params::edit::set_leg_id_mapping(&path, false, true, &expected).is_ok());
        let restored = Params::load(&path, false).unwrap();
        assert!(!restored.bus.feetech.leg_ids_mirrored);
        assert_eq!(restored.bus.feetech.directions, expected);
    }
    #[test]
    fn saves_correct_id_without_live_direction_change_and_refuses_stale_or_unsafe_restart() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        std::fs::write(&path, "[bus]\nprotocol = \"feetech-sts\"\n").unwrap();
        let params = Params::load(&path, true).unwrap();
        let state = RobotState::new(&params, &path, false, false);
        let status = servo_directions_request(&proto::ServoDirectionsParams::Status {}, &state);
        assert_eq!(status["pending_restart"], false);
        for (id, direction, confirmed) in [(30, -1, false), (99, -1, true), (30, 0, true)] {
            let result = servo_directions_request(
                &proto::ServoDirectionsParams::Save {
                    servo_id: id,
                    direction,
                    expected: vec![1; 15],
                    confirmed,
                },
                &state,
            );
            assert_eq!(result["accepted"], false);
        }
        let saved = servo_directions_request(
            &proto::ServoDirectionsParams::Save {
                servo_id: 30,
                direction: -1,
                expected: vec![1; 15],
                confirmed: true,
            },
            &state,
        );
        assert_eq!(saved["accepted"], true);
        assert_eq!(saved["pending_restart"], true);
        assert_eq!(saved["runtime"][5], 1);
        assert_eq!(saved["saved"][5], -1);
        assert_eq!(saved["saved"][6], 1);
        let restarted = RobotState::new(&Params::load(&path, true).unwrap(), &path, false, false);
        let status = servo_directions_request(&proto::ServoDirectionsParams::Status {}, &restarted);
        assert_eq!(status["pending_restart"], false);
        let stale = proto::ServoDirectionsParams::Restart {
            expected_leg_ids_mirrored: None,
            expected: vec![1; 15],
            confirmed: true,
        };
        assert_eq!(servo_directions_request(&stale, &state)["accepted"], false);
        state.servo_session_active.store(true, Ordering::Release);
        let expected = Params::load(&path, true).unwrap().bus.feetech.directions;
        let busy = proto::ServoDirectionsParams::Restart {
            expected_leg_ids_mirrored: None,
            expected,
            confirmed: true,
        };
        assert_eq!(servo_directions_request(&busy, &state)["accepted"], false);
        state.imu_simulated.store(true, Ordering::Relaxed);
        assert_eq!(servo_directions_request(&busy, &state)["accepted"], false);
    }
}

fn configure_imu_request(p: &proto::ImuConfigParams, state: &RobotState) -> serde_json::Value {
    if state.imu_simulated.load(Ordering::Relaxed) {
        return serde_json::json!({"accepted": false, "reason": "simulated robotd cannot edit hardware IMU configuration"});
    }
    configure_imu_file(&state.config_path, p)
}

fn restart_imu_request(p: &proto::ImuRestartParams, state: &RobotState) -> serde_json::Value {
    let refused = |reason: String| serde_json::json!({"accepted": false, "reason": reason});
    if !p.confirmed {
        return refused("operator confirmation is required".into());
    }
    if state.imu_simulated.load(Ordering::Relaxed) {
        return refused("simulated robotd cannot restart hardware services".into());
    }
    let safe = state.safe_to_restart();
    if !safe.safe {
        return refused(
            safe.reason
                .unwrap_or_else(|| "robotd is not safe to restart".into()),
        );
    }
    let params = match params::Params::load(&state.config_path, false) {
        Ok(params) => params,
        Err(error) => {
            return refused(format!(
                "cannot validate current IMU configuration: {error}"
            ));
        }
    };
    if params::imu_management::revision(params.bus.protocol, &params.bus.imu) != p.expected {
        return refused("IMU configuration changed; refresh before restarting".into());
    }
    if state.imu_runtime.revision == p.expected {
        return refused("there are no pending IMU settings to apply".into());
    }
    if params.bus.imu.source != params::ImuSourceKind::ImuDxl
        || !params
            .bus
            .imu
            .model
            .is_some_and(|model| model.calibration_supported())
        || params.bus.imu.resolve_mount(params.bus.protocol).is_err()
    {
        return refused("the selected IMU model is not verified and compatible".into());
    }
    // This process is the root-owned service manager for the control loop. Keep the privileged
    // operation fixed to robotd.service and defer it until the IPC acknowledgement is flushed.
    std::thread::spawn(|| {
        std::thread::sleep(Duration::from_millis(300));
        match std::process::Command::new("systemctl")
            .args(["--no-block", "restart", "robotd.service"])
            .status()
        {
            Ok(status) if status.success() => {
                tracing::info!("scheduled robotd restart to apply IMU configuration")
            }
            Ok(status) => tracing::error!(?status, "systemd refused scheduled robotd restart"),
            Err(error) => tracing::error!(%error, "cannot request robotd restart from systemd"),
        }
    });
    serde_json::json!({"accepted": true})
}

fn configure_imu_file(path: &std::path::Path, p: &proto::ImuConfigParams) -> serde_json::Value {
    let refused = |reason: String| serde_json::json!({"accepted": false, "reason": reason});
    if std::fs::canonicalize(&p.config_path).ok() != std::fs::canonicalize(path).ok()
        || std::fs::canonicalize(path).is_err()
    {
        return refused(
            "requested configuration path does not match robotd's configuration".into(),
        );
    }
    if p.model.is_some() == p.mount_correction_wxyz.is_some() {
        return refused("provide exactly one IMU model or mounting correction".into());
    }

    let result = if let Some(model) = p.model.as_deref() {
        let model = match model {
            "qingmu-a1" => params::ImuModel::QingmuA1,
            "qingmu-b1" => params::ImuModel::QingmuB1,
            _ => return refused(format!("unknown IMU model {model:?}")),
        };
        params::edit::select_imu_model(path, model, &p.expected)
    } else {
        params::edit::set_imu_mount_correction(
            path,
            p.mount_correction_wxyz
                .expect("one operation was validated"),
            &p.expected,
        )
    };
    if let Err(reason) = result {
        return refused(reason);
    }

    let parsed = match params::Params::load(path, false) {
        Ok(parsed) => parsed,
        Err(error) => {
            return refused(format!(
                "configuration was saved but could not be re-read: {error}"
            ));
        }
    };
    let mut management = params::imu_management::snapshot(&parsed);
    management["config_path"] =
        serde_json::json!(std::fs::canonicalize(path).unwrap_or_else(|_| path.to_owned()));
    serde_json::json!({"accepted": true, "management": management})
}

#[cfg(test)]
mod imu_config_tests {
    use super::*;

    fn config_file(path: &std::path::Path) {
        let mut config = params::Params::default();
        config.bus.protocol = params::BusProtocol::FeetechSts;
        std::fs::write(path, toml::to_string(&config).unwrap()).unwrap();
    }

    #[test]
    fn model_change_is_written_by_robotd_and_returns_the_new_revision() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        config_file(&path);
        let before = params::Params::load(&path, false).unwrap();
        let expected = params::imu_management::revision(before.bus.protocol, &before.bus.imu);
        let result = configure_imu_file(
            &path,
            &proto::ImuConfigParams {
                config_path: path.to_string_lossy().into_owned(),
                model: Some("qingmu-a1".into()),
                mount_correction_wxyz: None,
                expected,
            },
        );
        assert_eq!(result["accepted"], true);
        assert_eq!(result["management"]["config"]["imu"]["model"], "qingmu-a1");
        assert_ne!(result["management"]["revision"], "");
        assert!(
            std::fs::read_to_string(&path)
                .unwrap()
                .contains("qingmu-a1")
        );
    }

    #[test]
    fn stale_revision_refuses_without_writing() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        config_file(&path);
        let original = std::fs::read_to_string(&path).unwrap();
        let result = configure_imu_file(
            &path,
            &proto::ImuConfigParams {
                config_path: path.to_string_lossy().into_owned(),
                model: Some("qingmu-a1".into()),
                mount_correction_wxyz: None,
                expected: "stale".into(),
            },
        );
        assert_eq!(result["accepted"], false);
        assert_eq!(std::fs::read_to_string(&path).unwrap(), original);
    }

    #[test]
    fn calibration_is_saved_and_wrong_paths_or_ambiguous_edits_are_refused() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        config_file(&path);
        let before = params::Params::load(&path, false).unwrap();
        params::edit::select_imu_model(
            &path,
            params::ImuModel::QingmuA1,
            &params::imu_management::revision(before.bus.protocol, &before.bus.imu),
        )
        .unwrap();
        let before = params::Params::load(&path, false).unwrap();
        let mut request = proto::ImuConfigParams {
            config_path: path.to_string_lossy().into_owned(),
            model: None,
            mount_correction_wxyz: Some([1.0, 0.0, 0.0, 0.0]),
            expected: params::imu_management::revision(before.bus.protocol, &before.bus.imu),
        };
        let result = configure_imu_file(&path, &request);
        assert_eq!(result["accepted"], true, "{result}");
        assert_eq!(
            result["management"]["config"]["imu"]["mount_correction_wxyz"],
            serde_json::json!([1.0, 0.0, 0.0, 0.0])
        );
        let original = std::fs::read(&path).unwrap();
        request.config_path = dir.path().join("other.toml").to_string_lossy().into_owned();
        assert_eq!(configure_imu_file(&path, &request)["accepted"], false);
        request.config_path = path.to_string_lossy().into_owned();
        request.model = Some("qingmu-a1".into());
        assert_eq!(configure_imu_file(&path, &request)["accepted"], false);
        request.model = None;
        request.mount_correction_wxyz = None;
        assert_eq!(configure_imu_file(&path, &request)["accepted"], false);
        assert_eq!(std::fs::read(&path).unwrap(), original);
    }
}

fn dispatch_servo_session(
    state: &RobotState,
    intents: &Intents,
    id: proto::Id,
    params: &proto::ServoSessionParams,
    peer: Option<&str>,
) -> proto::Response {
    use proto::ServoSessionParams as Action;
    let Some(peer) = peer else {
        return proto::Response::err(
            Some(id),
            proto::Error::new(
                proto::code::PERMISSION_DENIED,
                "servo maintenance requires an identified local IPC connection",
            ),
        );
    };
    let result = match params {
        Action::Status => Ok(proto::ServoSessionResult {
            active: state.servo_session_active.load(Ordering::Acquire),
            bus_protocol: Some(state.servo_bus_protocol.clone()),
            ..Default::default()
        }),
        Action::Begin { supported } => {
            let sample = state.last_servo_sample_us.load(Ordering::Acquire);
            let stale = sample == 0
                || (state.started.elapsed().as_micros() as u64 + 1).saturating_sub(sample)
                    > 250_000;
            let reason = if state.shutdown.load(Ordering::Acquire) {
                Some("机器人正在关机，不能开始舵机维护")
            } else if state.moving.load(Ordering::Acquire) {
                Some("机器人正在运动或归位，请等待动作结束再开始舵机维护")
            } else if stale {
                Some("舵机反馈未就绪或超过 250ms 未更新，请检查总线与 robotd 控制环")
            } else if (!state.homed.load(Ordering::Acquire) || state.fallen.load(Ordering::Acquire))
                && !supported
            {
                Some(
                    "机器人尚未归位或姿态不适合站立维护，请先固定支撑机体并确认维护；不会自动归位或改变扭矩",
                )
            } else {
                None
            };
            if let Some(reason) = reason {
                return proto::Response::err(
                    Some(id),
                    proto::Error::new(proto::code::BUSY, reason),
                );
            }
            // Serialize maintenance takeover with driver claims. A driver arriving after this
            // guard is released observes `servo_session_active`; an existing driver is revoked
            // before maintenance is made visible.
            let mut driver_lease = match state.driver_session.lock() {
                Ok(lease) => lease,
                Err(_) => {
                    return proto::Response::err(
                        Some(id),
                        proto::Error::new(
                            proto::code::INTERNAL_ERROR,
                            "driver session lock is poisoned",
                        ),
                    );
                }
            };
            match state.servo_session.lock() {
                Ok(mut slot) => {
                    if slot
                        .as_ref()
                        .is_some_and(|lease| lease.last_seen.elapsed() >= SERVO_SESSION_TTL)
                    {
                        *slot = None;
                        state.servo_session_active.store(false, Ordering::Release);
                    }
                    if let Some(lease) = slot.as_mut() {
                        if lease.peer != peer {
                            return proto::Response::err(
                                Some(id),
                                proto::Error::new(
                                    proto::code::BUSY,
                                    "another local connection owns the servo session",
                                ),
                            );
                        }
                        lease.last_seen = Instant::now();
                        return proto::Response::ok(
                            Some(id),
                            &proto::ServoSessionResult {
                                active: true,
                                session_id: Some(lease.id.clone()),
                                bus_protocol: Some(state.servo_bus_protocol.clone()),
                                ..Default::default()
                            },
                        );
                    }
                    match new_servo_session_id() {
                        Ok(session_id) => {
                            state
                                .recovery
                                .lock()
                                .unwrap()
                                .fail("servo maintenance took ownership");
                            if let Some(owner) = driver_lease.owner.take() {
                                driver_lease.revoked.insert(owner);
                            }
                            intents.stop();
                            intents.clear_driver_pose();
                            *slot = Some(ServoLease {
                                id: session_id.clone(),
                                peer: peer.to_owned(),
                                last_seen: Instant::now(),
                            });
                            // A maintenance session is hold-only, never a paused gait.
                            // A fresh operator enable is required after release.
                            intents.stop();
                            intents.set_enabled(false);
                            state
                                .servo_maintenance_torque_off
                                .store(false, Ordering::Release);
                            state.servo_session_active.store(true, Ordering::Release);
                            Ok(proto::ServoSessionResult {
                                active: true,
                                session_id: Some(session_id),
                                bus_protocol: Some(state.servo_bus_protocol.clone()),
                                ..Default::default()
                            })
                        }
                        Err(error) => Err((proto::code::INTERNAL_ERROR, error)),
                    }
                }
                Err(_) => Err((
                    proto::code::INTERNAL_ERROR,
                    "servo session lock is poisoned".into(),
                )),
            }
        }
        Action::End { session_id } => match state.servo_session.lock() {
            Ok(mut slot)
                if slot
                    .as_ref()
                    .is_some_and(|lease| lease.id == *session_id && lease.peer == peer) =>
            {
                *slot = None;
                state.servo_session_active.store(false, Ordering::Release);
                if state
                    .servo_maintenance_torque_off
                    .swap(false, Ordering::AcqRel)
                {
                    // An explicit Studio torque-off survives handoff. The control loop restores
                    // the native HD1910 RAM snapshot before normal targets can resume.
                    intents.request_relax();
                }
                Ok(proto::ServoSessionResult::default())
            }
            Ok(slot) if slot.is_none() => Ok(proto::ServoSessionResult::default()),
            Ok(_) => Err((
                proto::code::PERMISSION_DENIED,
                "servo session ID is invalid, expired, or owned by another connection".into(),
            )),
            Err(_) => Err((
                proto::code::INTERNAL_ERROR,
                "servo session lock is poisoned".into(),
            )),
        },
        Action::Command {
            session_id,
            command,
        } => {
            let authorized = state
                .servo_session
                .lock()
                .map(|mut slot| {
                    if let Some(lease) = slot.as_mut()
                        && lease.id == *session_id
                        && lease.peer == peer
                        && lease.last_seen.elapsed() < SERVO_SESSION_TTL
                    {
                        lease.last_seen = Instant::now();
                        true
                    } else {
                        false
                    }
                })
                .unwrap_or(false);
            if !authorized || !state.servo_session_active.load(Ordering::Acquire) {
                return proto::Response::err(
                    Some(id),
                    proto::Error::new(
                        proto::code::PERMISSION_DENIED,
                        "servo session ID is invalid, expired, or owned by another connection",
                    ),
                );
            }
            match state.servo_maintenance.enqueue(command.clone()) {
                Ok(reply) => match servo_maintenance::ServoMaintenanceQueue::wait(
                    reply,
                    servo_maintenance::DEFAULT_REPLY_TIMEOUT,
                ) {
                    Ok(data) => Ok(proto::ServoSessionResult {
                        active: true,
                        session_id: Some(session_id.clone()),
                        data: Some(data),
                        ..Default::default()
                    }),
                    Err(error) => Err((proto::code::BUSY, error.to_string())),
                },
                Err(error) => Err((proto::code::BUSY, error.to_string())),
            }
        }
    };
    match result {
        Ok(result) => proto::Response::ok(Some(id), &result),
        Err((code, reason)) => proto::Response::err(Some(id), proto::Error::new(code, reason)),
    }
}

fn new_servo_session_id() -> Result<String, String> {
    let mut bytes = [0u8; 16];
    getrandom::fill(&mut bytes)
        .map_err(|error| format!("cannot create secure servo session ID: {error}"))?;
    Ok(bytes.iter().map(|byte| format!("{byte:02x}")).collect())
}

fn is_driver_control_call(call: &proto::Call) -> bool {
    matches!(
        call,
        proto::Call::RobotMove(_)
            | proto::Call::RobotHead(_)
            | proto::Call::RobotPose(_)
            | proto::Call::RobotMouth(_)
            | proto::Call::RobotLook(_)
            | proto::Call::RobotStop
            | proto::Call::RobotPark
            | proto::Call::RobotStandUp
            | proto::Call::RobotEnable(_)
            | proto::Call::RobotInit
            | proto::Call::RobotDo(_)
            | proto::Call::RobotSetMode(_)
    )
}

fn take_driver_session(lease: &mut DriverLease, peer: &str, intents: &Intents) {
    intents.cancel_park();
    if lease.owner.as_deref() != Some(peer) {
        if let Some(previous) = lease.owner.replace(peer.to_owned()) {
            lease.revoked.insert(previous);
        }
        lease.revoked.remove(peer);
    }
    // Explicit reacquisition on the same socket is also an entry-to-drive barrier.
    // Preserve ordinary stop semantics; only this lifecycle transition clears modes.
    intents.stop();
    intents.clear_driver_pose();
}

fn driver_session_request(
    state: &RobotState,
    intents: &Intents,
    peer: Option<&str>,
    params: proto::DriverSessionParams,
) -> Result<proto::IntentResult, proto::Error> {
    let peer = peer.ok_or_else(|| {
        proto::Error::new(
            proto::code::PERMISSION_DENIED,
            "driver session requires a socket peer",
        )
    })?;
    let mut lease = state.driver_session.lock().map_err(|_| {
        proto::Error::new(proto::code::INTERNAL_ERROR, "driver session lock poisoned")
    })?;
    if state.servo_session_active.load(Ordering::Acquire) {
        return Err(proto::Error::new(
            proto::code::BUSY,
            "robot control is leased to a Studio servo-maintenance session",
        ));
    }
    if params.on {
        if lease.revoked.contains(peer) {
            return Err(proto::Error::new(
                proto::code::BUSY,
                "revoked driver connection cannot reacquire; open a new connection",
            ));
        }
        if lease.owner.as_deref() != Some(peer) {
            state
                .recovery
                .lock()
                .unwrap()
                .fail("driver session taken over");
        }
        take_driver_session(&mut lease, peer, intents);
        Ok(proto::IntentResult::accepted())
    } else if lease.owner.as_deref() == Some(peer) {
        lease.owner = None;
        state
            .recovery
            .lock()
            .unwrap()
            .fail("driver session released");
        lease.revoked.insert(peer.to_owned());
        intents.stop();
        if state.trial_profile {
            intents.set_enabled(false);
        }
        intents.clear_driver_pose();
        Ok(proto::IntentResult::accepted())
    } else if lease.revoked.contains(peer) {
        // Cleanup may arrive after a safety override or a newer owner has already revoked this
        // connection. Make that release idempotent without touching the current owner's intents.
        Ok(proto::IntentResult::accepted())
    } else {
        Err(proto::Error::new(
            proto::code::PERMISSION_DENIED,
            "driver session is not owned by this connection",
        ))
    }
}

fn driver_control_guard<'a>(
    state: &'a RobotState,
    peer: Option<&str>,
) -> Result<std::sync::MutexGuard<'a, DriverLease>, proto::Error> {
    let lease = state.driver_session.lock().map_err(|_| {
        proto::Error::new(proto::code::INTERNAL_ERROR, "driver session lock poisoned")
    })?;
    if state.servo_session_active.load(Ordering::Acquire) {
        return Err(proto::Error::new(
            proto::code::BUSY,
            "robot control is leased to a Studio servo-maintenance session",
        ));
    }
    if peer.is_some_and(|peer| lease.revoked.contains(peer))
        || lease
            .owner
            .as_deref()
            .is_some_and(|owner| Some(owner) != peer)
    {
        return Err(proto::Error::new(
            proto::code::BUSY,
            "robot movement is leased to another controller or this connection was revoked",
        ));
    }
    Ok(lease)
}

fn servo_maintenance_blocks(call: &proto::Call) -> bool {
    matches!(
        call,
        proto::Call::RobotMove(_)
            | proto::Call::RobotHead(_)
            | proto::Call::RobotPose(_)
            | proto::Call::RobotMouth(_)
            | proto::Call::RobotLook(_)
            | proto::Call::RobotStop
            | proto::Call::RobotPark
            | proto::Call::RobotStandUp
            | proto::Call::RobotSound(_)
            | proto::Call::RobotTheremin(_)
            | proto::Call::RobotChorale(_)
            | proto::Call::RobotSetMode(_)
            | proto::Call::RobotLoadPolicy(_)
            | proto::Call::RobotRestartImu(_)
            | proto::Call::RobotShutdown
            | proto::Call::RobotEnable(_)
            | proto::Call::RobotInit
            | proto::Call::RobotRelax
            | proto::Call::RobotRebootMotors(_)
            | proto::Call::RobotDo(_)
    )
}

fn recovery_motion_input(call: &proto::Call) -> bool {
    matches!(
        call,
        proto::Call::RobotMove(_)
            | proto::Call::RobotHead(_)
            | proto::Call::RobotPose(_)
            | proto::Call::RobotMouth(_)
            | proto::Call::RobotDo(_)
            | proto::Call::RobotLook(_)
    )
}

/// Apply one-way continuous intents under the same maintenance and driver gates as RPCs.
/// A notification cannot report a refusal, so reject it before changing shared intent slots.
fn apply_notification_with_peer(
    state: &RobotState,
    intents: &Intents,
    peer: &str,
    call: &proto::Call,
) -> bool {
    if servo_maintenance_blocks(call) && state.servo_session_active.load(Ordering::Acquire) {
        return false;
    }
    let _driver_guard = if is_driver_control_call(call) {
        match driver_control_guard(state, Some(peer)) {
            Ok(guard) => Some(guard),
            Err(_) => return false,
        }
    } else {
        None
    };
    apply_intent(state, intents, call)
}

#[cfg(test)]
fn dispatch(
    state: &RobotState,
    intents: &Intents,
    id: proto::Id,
    call: &proto::Call,
) -> proto::Response {
    dispatch_with_peer(state, intents, id, call, None)
}

fn dispatch_with_peer(
    state: &RobotState,
    intents: &Intents,
    id: proto::Id,
    call: &proto::Call,
    peer: Option<&str>,
) -> proto::Response {
    if state.leg_mapping_pending.load(Ordering::Acquire)
        && (matches!(
            call,
            proto::Call::RobotInit
                | proto::Call::RobotDriverSession(proto::DriverSessionParams { on: true })
        ) || matches!(call, proto::Call::RobotEnable(params) if params.on || params.toggle))
    {
        return proto::Response::ok(
            Some(id),
            &proto::IntentResult::refused(
                "apply saved leg ID mapping by restarting robotd before initializing or driving",
            ),
        );
    }
    if let proto::Call::RobotDriverSession(params) = call {
        return match driver_session_request(state, intents, peer, *params) {
            Ok(result) => proto::Response::ok(Some(id), &result),
            Err(error) => proto::Response::err(Some(id), error),
        };
    }

    if servo_maintenance_blocks(call) && state.servo_session_active.load(Ordering::Relaxed) {
        return proto::Response::err(
            Some(id),
            proto::Error::new(
                proto::code::BUSY,
                "robot control is leased to a Studio servo-maintenance session",
            ),
        );
    }

    // Relax overrides the driver lease, but never the maintenance bus owner. Serialize the
    // check, revocation, and queued safety action with maintenance acquisition and driver claims.
    let mut driver_guard = if matches!(call, proto::Call::RobotRelax) {
        let mut guard = match state.driver_session.lock() {
            Ok(guard) => guard,
            Err(_) => {
                return proto::Response::err(
                    Some(id),
                    proto::Error::new(proto::code::INTERNAL_ERROR, "driver session lock poisoned"),
                );
            }
        };
        if state.servo_session_active.load(Ordering::Acquire) {
            return proto::Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::BUSY,
                    "robot control is leased to a Studio servo-maintenance session",
                ),
            );
        }
        if let Some(owner) = guard.owner.take() {
            guard.revoked.insert(owner);
            intents.stop();
            intents.clear_driver_pose();
        }
        Some(guard)
    } else if is_driver_control_call(call) {
        match driver_control_guard(state, peer) {
            Ok(guard) => Some(guard),
            Err(error) => return proto::Response::err(Some(id), error),
        }
    } else {
        None
    };

    let response = match call {
        proto::Call::RobotSetMode(_)
        | proto::Call::RobotLoadPolicy(_)
        | proto::Call::RobotSetSkill(_)
        | proto::Call::RobotReloadPolicies
            if state.recovery.lock().unwrap().active() =>
        {
            proto::Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::BUSY,
                    "stop the stand-up session before changing its movement policy",
                ),
            )
        }
        proto::Call::RobotStandUp => {
            if !state.trial_profile || mode_of(state.mode.load(Ordering::Relaxed)) != Mode::Walk {
                return proto::Response::err(
                    Some(id),
                    proto::Error::new(
                        proto::code::METHOD_NOT_FOUND,
                        "robot.standUp requires the ordinary-foot HD1910 profile",
                    ),
                );
            }
            let Some((lease, peer)) = driver_guard.as_mut().zip(peer) else {
                return proto::Response::err(
                    Some(id),
                    proto::Error::new(
                        proto::code::PERMISSION_DENIED,
                        "stand-up requires an identified driver connection",
                    ),
                );
            };
            let mut recovery = state.recovery.lock().unwrap();
            if !recovery.active()
                && (intents.enabled()
                    || intents.parking()
                    || state.leg_mapping_pending.load(Ordering::Acquire))
            {
                return proto::Response::err(
                    Some(id),
                    proto::Error::new(
                        proto::code::BUSY,
                        "stop driving and complete pending hardware changes before standing up",
                    ),
                );
            }
            if !recovery.active() {
                if lease.owner.is_none() {
                    take_driver_session(lease, peer, intents);
                }
                state.homed.store(false, Ordering::Release);
                intents.stop();
                intents.clear_driver_pose();
                let _ = intents.take_skills();
                if let Err(reason) = recovery.begin(Instant::now()) {
                    return proto::Response::err(
                        Some(id),
                        proto::Error::new(proto::code::INTERNAL_ERROR, reason),
                    );
                }
                let last = state.last_servo_sample_us.load(Ordering::Acquire);
                if last == 0
                    || (state.started.elapsed().as_micros() as u64 + 1).saturating_sub(last)
                        > 250_000
                {
                    recovery.fail("no fresh joint feedback; check the servo bus");
                }
            }
            recovery.expire_stale_feedback(Instant::now());
            proto::Response::ok(Some(id), &recovery.status())
        }
        proto::Call::RobotMouth(p)
            if p.open == 0.0 && state.recovery.lock().unwrap().blocks_drive() =>
        {
            // Drive-session preamble. The operator's old jaw intent is already cleared.
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }
        call if recovery_motion_input(call) && state.recovery.lock().unwrap().blocks_drive() => {
            proto::Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::BUSY,
                    "ground recovery owns movement; explicitly start walking after standing",
                ),
            )
        }
        proto::Call::RobotMove(_)
        | proto::Call::RobotHead(_)
        | proto::Call::RobotPose(_)
        | proto::Call::RobotMouth(_) => {
            apply_intent(state, intents, call);
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Gaze as a point: the IK runs here, against the same MJCF the policies train on,
        // and the answer is the joints the head was sent to — so a client can hold the gaze
        // by resending them as `robot.head`, or notice `clamped` and move the robot instead.
        // Never refused: an aim is an intent like `robot.head`, and the closest-possible
        // gaze at a clamped target is still the most useful thing the head can do.
        proto::Call::RobotLook(p) => {
            static HEAD_FK: std::sync::LazyLock<kinematics::head::HeadFk> =
                std::sync::LazyLock::new(kinematics::head::HeadFk::alpha);
            let gaze = HEAD_FK.look_at([p.x, p.y, p.z], p.neck_pitch);
            intents.set_head(gaze.joints);
            let [neck_pitch, head_pitch, head_yaw, head_roll] = gaze.joints;
            proto::Response::ok(
                Some(id),
                &proto::LookResult {
                    head: proto::HeadParams {
                        neck_pitch,
                        head_pitch,
                        head_yaw,
                        head_roll,
                    },
                    clamped: gaze.clamped,
                },
            )
        }

        // A skill request is queued for the loop's next tick. Refused here only for what
        // this side can already know — the skill was never configured, or the robot is
        // down; the loop still arbitrates against whatever move is mid-flight, exactly as
        // the prototype's buttons did.
        proto::Call::RobotDo(p) => {
            // Not refused for being down. A skill on a fallen robot is the human's call, and
            // refusing it is how a robot ends up unable to do the thing that would have
            // righted it.
            // Refused before the name is even looked at, because "accepted" followed by
            // nothing is the worst answer available: the loop drops a skill request whenever
            // the policy is not driving, and it says so only in the journal. That silence cost
            // an evening once already.
            let result = if !intents.enabled() {
                // Only the pad can start the policy: `robotctl robot` has `init` and `relax`
                // and no `enable`, so naming a command here would be naming one that does not
                // exist.
                proto::IntentResult::refused("the policy is not driving — press Start on the pad")
            } else if !state.skills_ready.load(Ordering::Acquire) {
                proto::IntentResult::refused(
                    "the driving policy is not ready for skills; wait for drive readiness and fresh feedback",
                )
            } else if queue_skill(state, intents, &p.skill) {
                proto::IntentResult::accepted()
            } else {
                let known = do_names(&state.policies.load());
                proto::IntentResult::refused(if known.is_empty() {
                    "this robot has no skills configured".to_owned()
                } else {
                    format!(
                        "no skill named {:?}; this robot has {}",
                        p.skill,
                        known.join(", ")
                    )
                })
            };
            proto::Response::ok(Some(id), &result)
        }

        // Picking the theremin up, or putting it down. Refused here for what this side can
        // already know — no voice, no depth frames, the feature switched off — and *not* for
        // circumstance: the loop puts the instrument down by itself when the robot starts
        // walking or goes over, which is a thing that happens after the answer.
        //
        // Note what the answer does not promise: arming. That takes about half a second of
        // depth frames, because the theremin's zero is whatever is in front of the duck at
        // that moment, and one frame is not a background. Whether it took, and the one
        // refusal a player will actually hit — a hand already in front of the beak — arrive
        // in `robot.state`'s theremin block.
        proto::Call::RobotTheremin(p) => {
            let result = if !state.has_voice {
                proto::ThereminResult {
                    accepted: false,
                    reason: Some("this robot has no voice to play a theremin in".to_owned()),
                }
            } else if p.active && !state.theremin_allowed {
                proto::ThereminResult {
                    accepted: false,
                    reason: Some(
                        "the theremin is off by default — turn `[theremin] enabled` on with \
                         `robotctl configure`, which offers the robotd restart it needs"
                            .to_owned(),
                    ),
                }
            } else if p.active && !state.theremin_ready.load(Ordering::Relaxed) {
                proto::ThereminResult {
                    accepted: false,
                    reason: Some(
                        "no depth frames — the ToF sensor is not delivering (is tofd running?)"
                            .to_owned(),
                    ),
                }
            } else {
                intents.request_theremin(p.active);
                proto::ThereminResult {
                    accepted: true,
                    reason: None,
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // A sound is queued for the loop's next tick. Never refused for *circumstance* —
        // unlike a skill it moves nothing, and a chirp out of a fallen robot is
        // diagnostics, not danger — but refused when this robot has no voice at all, the
        // same way `robot.do` refuses a skill that was never configured.
        //
        // That refusal is the whole value of `robotctl quack`: its job is to tell you which
        // duck you are talking to, and an accepted-then-silent quack inverts the answer —
        // you hear nothing, conclude you are on the wrong duck, and go looking.
        proto::Call::RobotSound(p) => {
            let result = if state.has_voice {
                intents.request_sound(*p);
                proto::IntentResult::accepted()
            } else {
                proto::IntentResult::refused(
                    "this robot has no voice: audio is disabled, or its bank is empty \
                     (run `sounds ensure-bank`)",
                )
            };
            proto::Response::ok(Some(id), &result)
        }

        // Sit, then power the machine off. Never refused for being inconvenient — a robot
        // that cannot sit (no sitstand policy, not driving) cuts torque and powers off
        // directly, which is still what was asked for.
        proto::Call::RobotShutdown => {
            intents.request_shutdown();
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Switch drive mode. Refused here for the two things this side knows: a mode nobody has
        // heard of, and a robot with no policy to switch between — the loop arbitrates the rest.
        //
        // "Already in that mode" is an acceptance rather than a refusal: the caller asked for a
        // state and that state is what they get, and a pad held a beat too long should not report
        // an error.
        proto::Call::RobotSetMode(p) => {
            let target = match p.mode.as_str() {
                "walk" => Some(Mode::Walk),
                "roller" => Some(Mode::Roller),
                _ => None,
            };
            let result = match target {
                None => proto::IntentResult::refused("mode must be \"walk\" or \"roller\""),
                Some(_) if state.policies.load().walk.is_none() => proto::IntentResult::refused(
                    "no policy on this robot, so there is nothing to switch between",
                ),
                Some(mode) => {
                    intents.request_mode_switch(mode_code(mode));
                    proto::IntentResult::accepted()
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // What each slot is running, from where, and why it is not running what was asked. Served
        // from the snapshot the control loop publishes, so it answers during startup too rather
        // than racing the first load.
        // The geometry the mapping fields of `robot.state` are stated in. Constant for the
        // life of the process, read from the same asset the FK runs on.
        proto::Call::RobotModel => proto::Response::ok(Some(id), &mapping::model()),

        proto::Call::RobotPolicies => proto::Response::ok(
            Some(id),
            &proto::PoliciesResult {
                mode: mode_of(state.mode.load(Ordering::Relaxed))
                    .as_str()
                    .to_owned(),
                enabled: state.policy_enabled,
                slots: state.policy_slots.load().as_ref().clone(),
                skills: state.policies.load().skills.clone(),
                // The same flag `robot.do` refuses on, so a client can wait for it rather than
                // be told no and guess whether asking again would help.
                homed: Some(state.homed.load(Ordering::Relaxed)),
                sitting: Some(state.sitting.load(Ordering::Relaxed)),
                change_error: state
                    .policy_change_error
                    .load_full()
                    .map(|e| e.as_ref().clone()),
            },
        ),

        // What each pad button runs. `robotd` answers rather than `configd`, which owns the rest
        // of `pad.*`, because this is the daemon that knows which skills exist — see the routing
        // comment on `Call::PadBindings`.
        proto::Call::PadBindings => {
            proto::Response::ok(Some(id), &pad_bindings_report(&state.config_path, state))
        }

        proto::Call::PadBind(p) => proto::Response::ok(Some(id), &bind_pad_request(p, state)),

        proto::Call::RobotSkills => proto::Response::ok(Some(id), &skills_report(state)),

        proto::Call::RobotSetSkill(p) => {
            proto::Response::ok(Some(id), &set_skill_request(p, state, intents))
        }

        proto::Call::RobotRemoveSkill(p) => {
            proto::Response::ok(Some(id), &remove_skill_request(p, state, intents))
        }

        proto::Call::RobotLoadPolicy(p) => {
            proto::Response::ok(Some(id), &load_policy_request(p, state, intents))
        }

        // Re-read every slot, whatever the paths say.
        //
        // The one case `robot.loadPolicy` cannot serve, and not for want of trying: installing a
        // newer official set swaps `/opt/robot/policies/current` underneath the slots, so every
        // path still resolves to the same string and `already_loaded` correctly concludes there
        // is nothing to do. It is right about the paths and wrong about the bytes. This is how
        // whatever moved the symlink says so.
        //
        // No short-circuit for the same reason: "already loaded" is the answer this exists to
        // disbelieve.
        proto::Call::RobotReloadPolicies => {
            let result = if !state.policy_enabled {
                proto::IntentResult::refused(
                    "policies are disabled on this robot; set [policy] enabled = true first",
                )
            } else {
                intents.request_policy_change(intents::PolicyChange::Reload);
                proto::IntentResult::accepted()
            };
            proto::Response::ok(Some(id), &result)
        }

        proto::Call::RobotMode => proto::Response::ok(
            Some(id),
            &proto::ModeResult {
                mode: mode_of(state.mode.load(Ordering::Relaxed))
                    .as_str()
                    .to_owned(),
            },
        ),

        // Handled by the caller, which owns the connection; answering here keeps the
        // request/response pairing in one place.
        // The acknowledgement carries the policy identity: it is constant for the life of the
        // process, so sending it once here costs nothing, where putting it on every frame
        // would allocate two strings per tick on the control thread.
        // Start or stop looking for other ducks. Refused for what this side can know: no voice to
        // sing with, and — the one that matters — a robot whose config has not opted in. A chorale
        // moves the mouth and the head, so an un-opted-in robot does not merely decline, it never
        // goes on the air at all.
        proto::Call::RobotChorale(p) => {
            let result = if !state.chorale_accepted {
                proto::ChoraleResult {
                    accepted: false,
                    reason: Some(
                        "this robot has not opted in to singing with others (`[chorale] accept` \
                         in robotd.toml)"
                            .to_owned(),
                    ),
                }
            } else if !state.has_voice {
                proto::ChoraleResult {
                    accepted: false,
                    reason: Some("this robot has no voice to sing with".to_owned()),
                }
            } else if let Some(id) = p.piece.filter(|id| !chorale::known_piece(*id)) {
                // Refused at the door with the catalogue, rather than accepted into the coin:
                // a pin that silently did not pin is exactly the confusion it exists to end.
                proto::ChoraleResult {
                    accepted: false,
                    reason: Some(format!(
                        "piece {id} is not on this robot — it has {}",
                        chorale::piece_catalogue()
                    )),
                }
            } else {
                intents.request_chorale(p.active, p.piece);
                proto::ChoraleResult {
                    accepted: true,
                    reason: None,
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // `btd` subscribing to what to advertise. The stream itself is set up by the caller; this
        // only acknowledges, and is deliberately not refused for a robot that has not opted in —
        // `btd` may subscribe at boot and the answer can change without it reconnecting.
        proto::Call::ChoraleSubscribe => proto::Response::ok(
            Some(id),
            &proto::ChoraleResult {
                accepted: true,
                reason: None,
            },
        ),

        proto::Call::RobotSubscribe(_) => {
            let policies = state.policies.load();
            proto::Response::ok(
                Some(id),
                &proto::SubscribeResult {
                    accepted: true,
                    walk: policies.walk.clone(),
                    stand: policies.stand.clone(),
                    sitstand: policies.sitstand.clone(),
                    ground_pick: policies.ground_pick.clone(),
                    skills: policies.skills.clone(),
                    unavailable: state.policy_error.load_full().map_or_else(
                        || {
                            policies.walk.is_none().then(|| {
                                "no policy configured; holding the startup pose".to_owned()
                            })
                        },
                        |e| Some(format!("policy would not load: {e}")),
                    ),
                },
            )
        }

        proto::Call::RobotStop => {
            intents.stop();
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        proto::Call::RobotPark => {
            let owner = driver_guard
                .as_ref()
                .and_then(|lease| lease.owner.as_deref());
            if owner.is_none() || owner != peer {
                return proto::Response::err(
                    Some(id),
                    proto::Error::new(
                        proto::code::PERMISSION_DENIED,
                        "parking requires the active driver session",
                    ),
                );
            }
            if !state.trial_profile {
                return proto::Response::ok(
                    Some(id),
                    &proto::IntentResult::refused("guarded parking requires an HD1910 profile"),
                );
            }
            state
                .recovery
                .lock()
                .unwrap()
                .fail("ground recovery stopped by parking");
            intents.stop();
            if intents.request_park() {
                state.homed.store(false, Ordering::Release);
            }
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // A refusal here is a normal answer with a reason, not an error: the client asked
        // something reasonable and the daemon declined. Gravity is never one of those
        // reasons — see below.
        proto::Call::RobotEnable(p) => {
            // `toggle` flips the robot's own state — the pad's Start. Evaluated here, not
            // in the client, because a client-side belief drifts (relax, shutdown, either
            // side restarting) and a stale one turns Start into a no-op every other press.
            let on = if p.toggle { !intents.enabled() } else { p.on };
            if p.stand_request_id.is_some() && (!p.on || p.toggle) {
                return proto::Response::ok(
                    Some(id),
                    &proto::IntentResult::refused(
                        "stand_request_id requires an explicit walking start",
                    ),
                );
            }
            let mut recovery = state.recovery.lock().unwrap();
            if !on {
                recovery.fail("ground recovery disabled by operator");
            } else if recovery.blocks_drive() || p.stand_request_id.is_some() {
                let result = if recovery.request_drive(p.stand_request_id) {
                    proto::IntentResult::accepted()
                } else {
                    proto::IntentResult::refused(
                        "stand-up request is not ready to hand over to driving",
                    )
                };
                return proto::Response::ok(Some(id), &result);
            }
            drop(recovery);
            if state.trial_profile
                && on
                && (!state.homed.load(Ordering::Relaxed)
                    || intents.parking()
                    || !state.imu_ready.load(Ordering::Relaxed)
                    || state.fallen.load(Ordering::Relaxed)
                    || !state.policy_enabled
                    || state.policy_error.load().is_some())
            {
                return proto::Response::ok(
                    Some(id),
                    &proto::IntentResult::refused(
                        "trial requires a loaded policy, fresh IMU and confirmed upright home; initialize first",
                    ),
                );
            }
            // Never refused for being down. Start on a robot lying on the floor is exactly
            // how someone asks it to stand back up, and it brings the robot up and hands it
            // to the standing policy like any other enable.
            let result = {
                intents.set_enabled(on);
                // HD1910 disable/EOF holds the measured pose. Explicit parking is the
                // separate owner-only path that returns an armed robot to HOME.
                proto::IntentResult {
                    accepted: true,
                    reason: Some(
                        if state.trial_profile {
                            if on {
                                "enable requested; control loop validates fresh feedback"
                            } else {
                                "disabled — holding measured pose"
                            }
                        } else if on {
                            "enabled — driving"
                        } else {
                            "disabled — returning to the home pose"
                        }
                        .to_owned(),
                    ),
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // Power to the joints, which is the pair `robot.enable` is not: enabling asks the *policy*
        // to drive and brings a limp robot up on the way, while these two are the decision itself.
        //
        // Both only *ask*. The control loop owns the only `RobotIo` handle, so nothing here touches
        // the bus — which is also why `robotd init` needs the daemon stopped and these do not.
        proto::Call::RobotInit => {
            let mut recovery = state.recovery.lock().unwrap();
            if recovery.active() {
                return proto::Response::ok(
                    Some(id),
                    &proto::IntentResult::refused("ground recovery in progress"),
                );
            }
            recovery.clear();
            // Never refused for gravity: init works whatever the robot is lying on, which
            // is the prototype's behaviour and what a bench actually needs.
            let result = {
                intents.request_init();
                proto::IntentResult::accepted()
            };
            proto::Response::ok(Some(id), &result)
        }

        // Never refused. Going limp is always safe *for the robot* — it is the people around it who
        // need to know, which is why `robotctl` asks for `--yes` and BLE cannot reach this at all.
        proto::Call::RobotRelax => {
            state
                .recovery
                .lock()
                .unwrap()
                .fail("ground recovery cancelled by torque release");
            intents.request_relax();
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Never refused: a robot with a tripped servo is exactly the one that needs it.
        proto::Call::RobotRebootMotors(p) => {
            state
                .recovery
                .lock()
                .unwrap()
                .fail("motors were asked to reboot");
            intents.request_reboot_motors(p.ids.clone());
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        proto::Call::RobotHealth => {
            let mut health = state.health();
            if let Some(execution) = health.execution.as_mut()
                && execution.ground_recovery.is_some()
            {
                let mut recovery = state.recovery.lock().unwrap();
                recovery.expire_stale_feedback(Instant::now());
                execution.ground_recovery = Some(recovery.status());
            }
            // A driver can poll between RPC acknowledgement and the next control tick.
            // Do not let yesterday's holding snapshot release today's parking lease.
            if intents.parking()
                && let Some(execution) = health.execution.as_mut()
            {
                execution.state = "parking".into();
                execution.policy_enabled = false;
            }
            proto::Response::ok(Some(id), &health)
        }
        proto::Call::RobotWalkTrace(p) => {
            let limit = p.limit.unwrap_or(16);
            if !(1..=16).contains(&limit) {
                return proto::Response::err(
                    Some(id),
                    proto::Error::new(
                        proto::code::INVALID_PARAMS,
                        "walk trace limit must be 1..16",
                    ),
                );
            }
            let (frames, retained) = {
                let trace = state.walk_trace.lock().unwrap_or_else(|p| p.into_inner());
                (trace.page(p.before_ns, usize::from(limit)), trace.len())
            };
            proto::Response::ok(
                Some(id),
                &serde_json::json!({
                    "joint_names": duck_control::JOINT_NAMES,
                    "joint_ids": duck_control::model::joint_ids(state.leg_ids_mirrored),
                    "retained_frames": retained,
                    "frames": frames
                }),
            )
        }
        proto::Call::RobotServoSession(params) => {
            dispatch_servo_session(state, intents, id, params, peer)
        }
        proto::Call::RobotConfigureImu(params) => {
            let result = configure_imu_request(params, state);
            proto::Response::ok(Some(id), &result)
        }
        proto::Call::RobotServoDirections(params) => {
            proto::Response::ok(Some(id), &servo_directions_request(params, state))
        }
        proto::Call::RobotServoProtocol(params) => {
            proto::Response::ok(Some(id), &servo_protocol_request(params, state))
        }
        proto::Call::RobotRestartImu(params) => {
            let result = restart_imu_request(params, state);
            proto::Response::ok(Some(id), &result)
        }
        proto::Call::RobotSafeToRestart => proto::Response::ok(Some(id), &state.safe_to_restart()),
        proto::Call::RobotModelApi => proto::Response::ok(
            Some(id),
            &proto::ModelApiResult {
                model_api: MODEL_API,
            },
        ),
        // No media stack, so no session can be live. `mediad` owns the real answer
        // (architecture.md §5.2); reporting `false` here is honest for now, and the updater
        // treats unknown as false anyway.
        proto::Call::RobotRemoteSessionActive => {
            proto::Response::ok(Some(id), &proto::SessionActiveResult { active: false })
        }
        proto::Call::Hello(_) => proto::Response::ok(
            Some(id),
            &proto::HelloResult {
                api_version: proto::API_VERSION,
                daemon_version: proto::semver::Version::parse(env!("CARGO_PKG_VERSION")).ok(),
                revision: proto::build_info!().revision.map(str::to_owned),
            },
        ),
        // `update.*` is `updaterd`'s namespace. A client reaching here aimed at the wrong
        // socket, so say that rather than report a generic failure.
        other => proto::Response::err(
            Some(id),
            proto::Error::new(
                proto::code::METHOD_NOT_FOUND,
                format!("{} is not served by robotd", other.method()),
            ),
        ),
    };
    drop(driver_guard);
    response
}

async fn write_line<T: serde::Serialize>(
    out: &mut tokio::net::unix::OwnedWriteHalf,
    message: &T,
) -> std::io::Result<()> {
    let mut line = serde_json::to_vec(message)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
    line.push(b'\n');
    out.write_all(&line).await?;
    out.flush().await
}

/// Resolve on SIGTERM (systemd stop) or SIGINT (Ctrl-C).
async fn shutdown() {
    use tokio::signal::unix::{SignalKind, signal};
    let mut term = match signal(SignalKind::terminate()) {
        Ok(s) => s,
        Err(e) => {
            tracing::warn!(error = %e, "cannot listen for SIGTERM");
            return std::future::pending().await;
        }
    };
    let mut int = match signal(SignalKind::interrupt()) {
        Ok(s) => s,
        Err(_) => return std::future::pending().await,
    };
    tokio::select! {
        _ = term.recv() => {}
        _ = int.recv() => {}
    }
}

/// What `robot.state` carries for a mapper, and what `robot.model` answers: sensor poses from
/// the head FK, and the static geometry they are stated in. One place, the `kinematics` crate,
/// so a laptop or a server that pairs a picture with a pose asks rather than transcribes.
mod mapping {
    use std::sync::LazyLock;

    use duck_ipc_proto as proto;

    static FK: LazyLock<kinematics::head::HeadFk> = LazyLock::new(kinematics::head::HeadFk::alpha);
    static TOF: LazyLock<kinematics::tof::Reprojector> =
        LazyLock::new(kinematics::tof::Reprojector::alpha);

    /// The head joints, in [`kinematics::head::HeadFk`]'s order, out of a full joint vector.
    const HEAD: [&str; 4] = ["neck_pitch", "head_pitch", "head_yaw", "head_roll"];

    pub fn head_joints_of(positions: &[f64]) -> [f64; 4] {
        let mut out = [0.0; 4];
        for (slot, name) in out.iter_mut().zip(HEAD) {
            if let Some(i) = proto::JOINT_NAMES.iter().position(|n| *n == name) {
                *slot = positions.get(i).copied().unwrap_or(0.0);
            }
        }
        out
    }

    fn pose(p: kinematics::Pose) -> proto::PoseState {
        proto::PoseState {
            pos: p.pos,
            quat: p.quat.wxyz(),
        }
    }

    /// Every body's pose in the trunk frame, in [`Model::body_names`] order, from the full measured
    /// joint vector — the whole skeleton for a viewer. The model's joint order is the MJCF's, not
    /// the wire's, so the angles are gathered by name from [`proto::JOINT_NAMES`]-ordered positions.
    pub fn skeleton_at(positions: &[f64]) -> Vec<proto::PoseState> {
        let model = kinematics::Model::alpha();
        let angles: Vec<f64> = model
            .joint_names()
            .map(|n| {
                proto::JOINT_NAMES
                    .iter()
                    .position(|w| *w == n)
                    .and_then(|i| positions.get(i).copied())
                    .unwrap_or(0.0)
            })
            .collect();
        model.body_poses(&angles).into_iter().map(pose).collect()
    }

    fn skeleton_links() -> Vec<proto::SkeletonLink> {
        let model = kinematics::Model::alpha();
        let parents = model.body_parents();
        model
            .body_names()
            .enumerate()
            .map(|(i, name)| proto::SkeletonLink {
                name: name.to_owned(),
                parent: parents[i],
            })
            .collect()
    }

    pub fn frames_at(head: [f64; 4]) -> proto::FramesState {
        proto::FramesState {
            camera: pose(FK.camera_in_trunk_cv2(head)),
            tof: pose(FK.tof_in_trunk(head)),
            head_imu: FK.head_imu_in_trunk(head).map(pose),
        }
    }

    pub fn model() -> proto::ModelResult {
        let model = kinematics::Model::alpha();
        proto::ModelResult {
            asset: "alpha".to_owned(),
            trunk_height_m: model.trunk_height_m(),
            joint_names: proto::JOINT_NAMES.iter().map(|s| (*s).to_owned()).collect(),
            head_joints: HEAD.iter().map(|s| (*s).to_owned()).collect(),
            tof_beams: TOF.beams().to_vec(),
            tof_fov_deg: kinematics::tof::FOV_DEG,
            frames_at_zero: frames_at([0.0; 4]),
            skeleton: skeleton_links(),
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn head_joints_come_out_of_the_wire_order() {
            let mut joints = [0.0; 15];
            joints[5] = 0.1;
            joints[6] = 0.2;
            joints[7] = 0.3;
            joints[8] = 0.4;
            assert_eq!(head_joints_of(&joints), [0.1, 0.2, 0.3, 0.4]);
        }

        #[test]
        fn the_model_says_what_the_frames_are_stated_in() {
            let m = model();
            assert_eq!(m.tof_beams.len(), 64);
            assert_eq!(m.joint_names.len(), 15);
            assert!(m.trunk_height_m > 0.05 && m.trunk_height_m < 0.3);
            // Camera and ToF are parallel, a couple of centimetres apart.
            let f = m.frames_at_zero;
            let d: f64 = (0..3)
                .map(|i| (f.camera.pos[i] - f.tof.pos[i]).powi(2))
                .sum::<f64>()
                .sqrt();
            assert!(d > 0.01 && d < 0.05, "camera-tof distance {d}");
        }

        #[test]
        fn the_skeleton_topology_and_poses_line_up() {
            let links = model().skeleton;
            assert!(!links.is_empty(), "a skeleton is served");
            assert_eq!(links[0].parent, None, "the root has no parent");
            assert!(
                links[1..].iter().all(|l| l.parent.is_some()),
                "every other link has a parent"
            );
            // A pose per link, in the same order, and every parent precedes its child.
            let poses = skeleton_at(&[0.0; 15]);
            assert_eq!(poses.len(), links.len(), "one pose per link");
            assert!(
                links
                    .iter()
                    .enumerate()
                    .all(|(i, l)| l.parent.is_none_or(|p| p < i))
            );
        }

        #[test]
        fn the_skeleton_moves_with_a_leg_joint() {
            let mut bent = [0.0; 15];
            let knee = proto::JOINT_NAMES
                .iter()
                .position(|n| n.contains("knee"))
                .expect("a knee joint");
            bent[knee] = 0.8;
            // Bending a knee moves some body, but never the root (trunk_base sits at identity).
            let rest = skeleton_at(&[0.0; 15]);
            let moved = skeleton_at(&bent);
            assert_eq!(rest[0].pos, moved[0].pos, "the root does not move");
            assert!(
                rest.iter().zip(&moved).any(|(a, b)| a.pos != b.pos),
                "a leg body moved"
            );
        }

        #[test]
        fn frames_move_with_the_head() {
            let a = frames_at([0.0; 4]).camera.pos;
            let b = frames_at([0.0, 0.0, 1.0, 0.0]).camera.pos;
            assert!(a != b);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tokio::io::{AsyncBufReadExt, AsyncWriteExt};

    #[test]
    fn default_walk_rate_bounds_the_recorded_left_ankle_step() {
        let limits = hd1910_walk_limits(&params::WalkProtection::default());
        assert_eq!(limits.max_velocity_rad_s.iter().flatten().count(), 10);
        assert!(limits.max_tracking_error_rad.iter().all(Option::is_none));
        let ankle = duck_control::model::joint_index("left_ankle").unwrap();
        let mut previous = DEFAULT_POSITION;
        previous[ankle] = (-38.784_f64).to_radians();
        let mut requested = previous;
        requested[ankle] = 8.240_f64.to_radians();
        let mut guard = trial_safety::WalkGuard::default();
        let period = Duration::from_millis(20);
        guard
            .prepare(0, period, Some(&previous), None, &previous, &limits)
            .unwrap();
        let step = guard
            .prepare(
                20_000_000,
                period,
                Some(&previous),
                Some(&previous),
                &requested,
                &limits,
            )
            .unwrap();
        assert_eq!(step.rate_limited_mask, 1 << ankle);
        assert!((step.targets[ankle].to_degrees() - (-25.224)).abs() < 1e-9);
    }

    #[test]
    fn walk_trace_rpc_preserves_missing_receipts_and_uses_exclusive_cursor() {
        let (_dir, state) = state_over("");
        let intents = Intents::new();
        for t_ns in [10, 20, 30] {
            state
                .walk_trace
                .lock()
                .unwrap()
                .push(trial_safety::WalkFrame {
                    t_ns,
                    ..Default::default()
                });
        }
        let read = |before_ns, limit| {
            let call = proto::Call::RobotWalkTrace(proto::WalkTraceParams { before_ns, limit });
            dispatch_with_peer(&state, &intents, proto::Id::Number(1), &call, None)
        };
        let result = read(Some(30), Some(1)).result.unwrap();
        assert_eq!(result["retained_frames"], 3);
        assert_eq!(result["frames"].as_array().unwrap().len(), 1);
        assert_eq!(result["frames"][0]["t_ns"], 20);
        assert!(result["frames"][0]["issued"].is_null());
        assert_eq!(result["joint_names"].as_array().unwrap().len(), NUM_JOINTS);
        for limit in [0, 17] {
            assert_eq!(
                read(None, Some(limit)).error.unwrap().code,
                proto::code::INVALID_PARAMS
            );
        }
    }

    #[test]
    fn trial_runtime_readiness_does_not_recheck_fallen() {
        let state = RobotState::new(
            &Params::default(),
            Path::new("/test/robotd.toml"),
            false,
            false,
        );
        for fallen in [false, true] {
            state.fallen.store(fallen, Ordering::Relaxed);
            assert!(Bringup::Ready.ready_to_drive(true, false));
            assert!(Bringup::Ready.ready_to_drive(false, true));
            assert!(!Bringup::Ready.ready_to_drive(false, false));
            assert!(!Bringup::Limp.ready_to_drive(true, false));
            assert!(
                !Bringup::Homing {
                    from: [0.0; NUM_JOINTS],
                    since: Instant::now(),
                }
                .ready_to_drive(false, true)
            );
        }
    }

    fn fake_params() -> Params {
        let mut params = Params::default();
        params.bus.imu.source = params::ImuSourceKind::Embedded;
        params
    }

    #[test]
    fn servo_maintenance_lease_is_connection_bound_and_same_owner_is_idempotent() {
        let (_dir, state) = state_over("");
        state.homed.store(true, Ordering::Relaxed);
        state.last_servo_sample_us.store(
            state.started.elapsed().as_micros() as u64 + 1,
            Ordering::Release,
        );
        let intents = Intents::new();
        let id = || proto::Id::Number(1);
        let driver = proto::Call::RobotDriverSession(proto::DriverSessionParams { on: true });
        assert!(
            dispatch_with_peer(&state, &intents, id(), &driver, Some("uid:driver"))
                .error
                .is_none()
        );
        let begin =
            proto::Call::RobotServoSession(proto::ServoSessionParams::Begin { supported: false });
        let first =
            dispatch_with_peer(&state, &intents, id(), &begin, Some("uid:agent-connection"));
        let first: proto::ServoSessionResult = first.result_as().unwrap();
        let token = first.session_id.unwrap();
        assert_eq!(first.bus_protocol.as_deref(), Some("dynamixel2"));
        assert_eq!(state.driver_session.lock().unwrap().owner, None);
        assert!(
            !intents.enabled(),
            "maintenance must not preserve an active gait"
        );
        assert_eq!(intents.snapshot().command.twist, [0.0; 3]);
        let again =
            dispatch_with_peer(&state, &intents, id(), &begin, Some("uid:agent-connection"));
        let again: proto::ServoSessionResult = again.result_as().unwrap();
        assert_eq!(again.session_id.as_deref(), Some(token.as_str()));
        let blocked = dispatch_with_peer(
            &state,
            &intents,
            id(),
            &proto::Call::RobotLook(proto::LookParams {
                x: 0.2,
                y: 0.0,
                z: 0.3,
                neck_pitch: 0.0,
            }),
            Some("uid:agent-connection"),
        );
        assert_eq!(blocked.error.unwrap().code, proto::code::BUSY);
        let blocked_stop = dispatch_with_peer(
            &state,
            &intents,
            id(),
            &proto::Call::RobotRelax,
            Some("uid:agent-connection"),
        );
        assert_eq!(blocked_stop.error.unwrap().code, proto::code::BUSY);
        let blocked_restart = dispatch_with_peer(
            &state,
            &intents,
            id(),
            &proto::Call::RobotRestartImu(proto::ImuRestartParams {
                expected: "test".into(),
                confirmed: true,
            }),
            Some("uid:agent-connection"),
        );
        assert_eq!(blocked_restart.error.unwrap().code, proto::code::BUSY);

        let end = proto::Call::RobotServoSession(proto::ServoSessionParams::End {
            session_id: token.clone(),
        });
        let refused =
            dispatch_with_peer(&state, &intents, id(), &end, Some("uid:other-connection"));
        assert_eq!(refused.error.unwrap().code, proto::code::PERMISSION_DENIED);
        assert!(state.servo_session_active.load(Ordering::Acquire));
        let accepted =
            dispatch_with_peer(&state, &intents, id(), &end, Some("uid:agent-connection"));
        assert!(accepted.error.is_none());
        assert!(!state.servo_session_active.load(Ordering::Acquire));
        assert_eq!(
            intents.take_power_request(),
            None,
            "handoff without an explicit Studio torque-off must not request relax"
        );
        let delayed_move = proto::Call::RobotMove(proto::MoveParams {
            vx: 0.1,
            vy: 0.0,
            vyaw: 0.0,
        });
        assert_eq!(
            dispatch_with_peer(&state, &intents, id(), &delayed_move, Some("uid:driver"))
                .error
                .unwrap()
                .code,
            proto::code::BUSY,
            "maintenance takeover must permanently revoke the prior driver peer"
        );
    }

    #[test]
    fn driver_session_takeover_rejects_old_peer_and_release_is_a_stale_intent_barrier() {
        let (_dir, state) = state_over("");
        let intents = Arc::new(Intents::new());
        let id = || proto::Id::Number(1);
        let begin = || proto::Call::RobotDriverSession(proto::DriverSessionParams { on: true });
        let first = dispatch_with_peer(&state, &intents, id(), &begin(), Some("uid:first"));
        assert!(first.error.is_none());

        intents.set_pose(intents::PoseIntent {
            body: [0.1, 0.2, 0.3],
            active: true,
        });
        intents.set_head([0.1, 0.2, 0.3, 0.4]);
        intents.set_mouth(1.0);
        let second = dispatch_with_peer(&state, &intents, id(), &begin(), Some("uid:second"));
        assert!(
            second.error.is_none(),
            "explicit acquisition permits takeover"
        );
        assert_eq!(intents.snapshot().command.twist, [0.0; 3]);
        assert_eq!(intents.snapshot().pose, intents::PoseIntent::default());
        assert_eq!(intents.snapshot().command.head, [0.0; 4]);
        assert_eq!(intents.snapshot().mouth, 0.0);

        let late_acquire = dispatch_with_peer(&state, &intents, id(), &begin(), Some("uid:first"));
        assert_eq!(
            late_acquire.error.unwrap().code,
            proto::code::BUSY,
            "revoked connection cannot revive ownership with a delayed acquire"
        );

        let stale_move = proto::Call::RobotMove(proto::MoveParams {
            vx: 0.2,
            vy: 0.0,
            vyaw: 0.0,
        });
        let refused = dispatch_with_peer(&state, &intents, id(), &stale_move, Some("uid:first"));
        assert_eq!(refused.error.unwrap().code, proto::code::BUSY);
        assert_eq!(intents.snapshot().command.twist, [0.0; 3]);
        assert!(!apply_notification_with_peer(
            &state,
            &intents,
            "uid:first",
            &stale_move
        ));
        assert_eq!(
            intents.snapshot().command.twist,
            [0.0; 3],
            "a delayed one-way notification must be rejected before writing intent"
        );

        let accepted = dispatch_with_peer(&state, &intents, id(), &stale_move, Some("uid:second"));
        assert!(accepted.error.is_none());
        assert_eq!(intents.snapshot().command.twist, [0.2, 0.0, 0.0]);
        intents.set_pose(intents::PoseIntent {
            body: [0.03, 0.02, 0.01],
            active: true,
        });
        intents.set_head([0.4, 0.3, 0.2, 0.1]);
        intents.set_mouth(0.6);

        // A socket-close guard from a superseded controller must not clear the current
        // controller's command or pose. This is the delayed-disconnect race seen with tabs.
        let old_owner_release =
            proto::Call::RobotDriverSession(proto::DriverSessionParams { on: false });
        assert!(
            dispatch_with_peer(
                &state,
                &intents,
                id(),
                &old_owner_release,
                Some("uid:first")
            )
            .error
            .is_none(),
            "release from a previously revoked connection is an idempotent cleanup"
        );
        assert_eq!(intents.snapshot().command.twist, [0.2, 0.0, 0.0]);
        assert_eq!(
            state.driver_session.lock().unwrap().owner.as_deref(),
            Some("uid:second")
        );

        let delayed_old_close = ServoConnectionGuard {
            state: Arc::clone(&state),
            intents: intents.clone(),
            peer: "uid:first".into(),
        };
        drop(delayed_old_close);
        assert_eq!(intents.snapshot().mouth, 0.6);
        assert_eq!(intents.snapshot().command.twist, [0.2, 0.0, 0.0]);
        assert_eq!(intents.snapshot().pose.body, [0.03, 0.02, 0.01]);
        assert_eq!(intents.snapshot().command.head, [0.4, 0.3, 0.2, 0.1]);
        assert_eq!(
            state.driver_session.lock().unwrap().owner.as_deref(),
            Some("uid:second")
        );

        assert!(
            dispatch_with_peer(&state, &intents, id(), &begin(), Some("uid:second"))
                .error
                .is_none()
        );
        assert_eq!(intents.snapshot().command.twist, [0.0; 3]);
        assert_eq!(intents.snapshot().pose, intents::PoseIntent::default());
        assert_eq!(
            intents.snapshot().command.head,
            [0.0; 4],
            "same-owner explicit re-entry also clears previously latched modes"
        );

        assert_eq!(intents.snapshot().mouth, 0.0);
        intents.set_mouth(0.8);
        let current_owner_close = ServoConnectionGuard {
            state: Arc::clone(&state),
            intents: Arc::clone(&intents),
            peer: "uid:second".into(),
        };
        drop(current_owner_close);
        assert_eq!(intents.snapshot().mouth, 0.0);
        assert_eq!(intents.snapshot().command.twist, [0.0; 3]);
        assert_eq!(intents.snapshot().pose, intents::PoseIntent::default());
        assert_eq!(intents.snapshot().command.head, [0.0; 4]);
        assert_eq!(state.driver_session.lock().unwrap().owner, None);
        // EOF retires the peer identity; there is no live socket on which another
        // message can arrive. Do not retain unbounded tombstones for closed sockets.
        assert!(
            !state
                .driver_session
                .lock()
                .unwrap()
                .revoked
                .contains("uid:second")
        );
    }

    #[test]
    fn parking_requires_the_current_driver_and_an_enabled_gait() {
        let (_dir, mut state) = state_over("");
        Arc::get_mut(&mut state).unwrap().trial_profile = true;
        let intents = Intents::new();
        let call = |method: proto::Call, who: &str| {
            dispatch_with_peer(&state, &intents, proto::Id::Number(1), &method, Some(who))
        };
        assert!(call(proto::Call::RobotPark, "a").error.is_some());
        let acquire = || proto::Call::RobotDriverSession(proto::DriverSessionParams { on: true });
        assert!(call(acquire(), "a").error.is_none());
        assert!(call(proto::Call::RobotPark, "a").error.is_none());
        assert!(!intents.parking());
        intents.set_enabled(true);
        assert!(call(proto::Call::RobotStop, "a").error.is_none());
        assert!(intents.enabled());
        assert!(call(proto::Call::RobotPark, "b").error.is_some());
        assert!(call(proto::Call::RobotPark, "a").error.is_none());
        assert!(!intents.enabled());
        assert!(intents.parking());
        assert_eq!(intents.take_power_request(), None);
        assert!(call(acquire(), "b").error.is_none());
        assert!(!intents.parking());
        assert!(call(proto::Call::RobotPark, "a").error.is_some());
        intents.set_enabled(true);
        assert!(call(proto::Call::RobotPark, "b").error.is_none());
        assert!(call(proto::Call::RobotRelax, "a").error.is_none());
        assert!(!intents.parking());
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Relax)
        );
    }

    #[test]
    fn robot_stop_clears_velocity_without_clearing_body_pose_and_relax_overrides_driver_lease() {
        let (_dir, state) = state_over("");
        let intents = Intents::new();
        let id = || proto::Id::Number(1);
        let begin = proto::Call::RobotDriverSession(proto::DriverSessionParams { on: true });
        assert!(
            dispatch_with_peer(&state, &intents, id(), &begin, Some("uid:owner"))
                .error
                .is_none()
        );
        intents.set_pose(intents::PoseIntent {
            body: [0.01, 0.02, 0.03],
            active: true,
        });
        intents.set_mouth(1.0);
        let move_call = proto::Call::RobotMove(proto::MoveParams {
            vx: 0.2,
            vy: 0.0,
            vyaw: 0.0,
        });
        assert!(
            dispatch_with_peer(&state, &intents, id(), &move_call, Some("uid:owner"))
                .error
                .is_none()
        );
        assert!(
            dispatch_with_peer(
                &state,
                &intents,
                id(),
                &proto::Call::RobotStop,
                Some("uid:owner")
            )
            .error
            .is_none()
        );
        assert_eq!(intents.snapshot().command.twist, [0.0; 3]);
        assert_eq!(
            intents.snapshot().pose.body,
            [0.01, 0.02, 0.03],
            "parking must not implicitly clear a separately-owned body mode"
        );
        assert_eq!(
            intents.snapshot().mouth,
            1.0,
            "zero twist preserves a held trigger"
        );

        let relax = dispatch_with_peer(
            &state,
            &intents,
            id(),
            &proto::Call::RobotRelax,
            Some("uid:safety-client"),
        );
        assert!(relax.error.is_none(), "relax overrides driver ownership");
        assert_eq!(intents.snapshot().mouth, 0.0);
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Relax)
        );
        assert_eq!(intents.snapshot().command.twist, [0.0; 3]);
        assert_eq!(intents.snapshot().pose, intents::PoseIntent::default());
        assert_eq!(
            dispatch_with_peer(&state, &intents, id(), &move_call, Some("uid:owner"))
                .error
                .unwrap()
                .code,
            proto::code::BUSY,
            "the previous owner cannot restore motion after relax"
        );
    }

    #[test]
    fn expired_servo_maintenance_lease_can_be_reclaimed_by_a_new_connection() {
        let (_dir, state) = state_over("");
        state.homed.store(true, Ordering::Relaxed);
        state.last_servo_sample_us.store(
            state.started.elapsed().as_micros() as u64 + 1,
            Ordering::Release,
        );
        let intents = Intents::new();
        let id = || proto::Id::Number(1);
        let begin =
            proto::Call::RobotServoSession(proto::ServoSessionParams::Begin { supported: false });
        let first = dispatch_with_peer(&state, &intents, id(), &begin, Some("uid:first"));
        let first: proto::ServoSessionResult = first.result_as().unwrap();
        let old_token = first.session_id.unwrap();

        state
            .servo_session
            .lock()
            .unwrap()
            .as_mut()
            .unwrap()
            .last_seen = Instant::now() - SERVO_SESSION_TTL - Duration::from_millis(1);

        let second = dispatch_with_peer(&state, &intents, id(), &begin, Some("uid:second"));
        let second: proto::ServoSessionResult = second.result_as().unwrap();
        let new_token = second.session_id.unwrap();
        assert_ne!(new_token, old_token);
        assert!(state.servo_session_active.load(Ordering::Acquire));
        assert_eq!(
            state.servo_session.lock().unwrap().as_ref().unwrap().peer,
            "uid:second"
        );
    }

    #[cfg(unix)]
    #[tokio::test]
    async fn closing_the_owning_ipc_connection_releases_servo_lease_immediately() {
        let (_dir, state) = state_over("");
        state.homed.store(true, Ordering::Relaxed);
        state.last_servo_sample_us.store(
            state.started.elapsed().as_micros() as u64 + 1,
            Ordering::Release,
        );
        let intents = Arc::new(Intents::new());
        let socket_dir = tempfile::tempdir().unwrap();
        let socket_path = socket_dir.path().join("robot.sock");
        let listener = UnixListener::bind(&socket_path).unwrap();
        let client = UnixStream::connect(&socket_path).await.unwrap();
        let (server, _) = listener.accept().await.unwrap();
        let handler = tokio::spawn(handle(Arc::clone(&state), intents, server));

        let request = proto::Request::call(
            proto::Id::Number(1),
            &proto::Call::RobotServoSession(proto::ServoSessionParams::Begin { supported: false }),
        );
        let mut line = serde_json::to_vec(&request).unwrap();
        line.push(b'\n');
        let mut client = client;
        client.write_all(&line).await.unwrap();
        let mut reader = BufReader::new(client);
        let mut response = String::new();
        reader.read_line(&mut response).await.unwrap();
        let response: proto::Response = serde_json::from_str(&response).unwrap();
        assert!(response.error.is_none());
        assert!(state.servo_session_active.load(Ordering::Acquire));

        drop(reader);
        handler.await.unwrap().unwrap();
        assert!(!state.servo_session_active.load(Ordering::Acquire));
        assert!(state.servo_session.lock().unwrap().is_none());
    }

    #[test]
    fn servo_maintenance_support_confirmation_and_hard_gates() {
        for case in [
            "unhomed", "fallen", "moving", "shutdown", "missing", "stale",
        ] {
            let (_dir, state) = state_over("");
            let intents = Intents::new();
            state.homed.store(case != "unhomed", Ordering::Release);
            state.fallen.store(case == "fallen", Ordering::Release);
            state.moving.store(case == "moving", Ordering::Release);
            state.shutdown.store(case == "shutdown", Ordering::Release);
            if case == "stale" {
                std::thread::sleep(Duration::from_millis(260));
            }
            let sample = match case {
                "missing" => 0,
                "stale" => 1,
                _ => state.started.elapsed().as_micros() as u64 + 1,
            };
            state.last_servo_sample_us.store(sample, Ordering::Release);
            for supported in [false, true] {
                let call =
                    proto::Call::RobotServoSession(proto::ServoSessionParams::Begin { supported });
                let result =
                    dispatch_with_peer(&state, &intents, proto::Id::Number(1), &call, Some("test"));
                let allowed = supported && matches!(case, "unhomed" | "fallen");
                assert_eq!(
                    result.error.is_none(),
                    allowed,
                    "{case}, supported={supported}"
                );
                if allowed {
                    assert_eq!(state.homed.load(Ordering::Acquire), case != "unhomed");
                    assert!(!state.moving.load(Ordering::Acquire));
                }
            }
        }
    }

    /// A `RobotState` over a real config file, for the two calls that write one.
    fn state_over(text: &str) -> (tempfile::TempDir, Arc<RobotState>) {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("robotd.toml");
        std::fs::write(&path, text).expect("write");
        let params = Params::load(&path, true).expect("valid config");
        let state = Arc::new(RobotState::new(&params, &path, false, false));
        (dir, state)
    }

    #[test]
    fn imu_restart_rejects_missing_confirmation_stale_config_and_walking_state() {
        let mut params = Params::default();
        params.bus.protocol = params::BusProtocol::FeetechSts;
        params.bus.imu.source = params::ImuSourceKind::ImuDxl;
        params.bus.imu.model = Some(params::ImuModel::QingmuA1);
        let text = toml::to_string(&params).unwrap();
        let (_dir, state) = state_over(&text);
        let current = params::imu_management::revision(params.bus.protocol, &params.bus.imu);
        assert_eq!(
            restart_imu_request(
                &proto::ImuRestartParams {
                    expected: current.clone(),
                    confirmed: false,
                },
                &state
            )["accepted"],
            false
        );
        assert_eq!(
            restart_imu_request(
                &proto::ImuRestartParams {
                    expected: "stale".into(),
                    confirmed: true,
                },
                &state
            )["accepted"],
            false
        );
        assert_eq!(
            restart_imu_request(
                &proto::ImuRestartParams {
                    expected: current.clone(),
                    confirmed: true,
                },
                &state
            )["accepted"],
            false,
            "a restart without pending settings is refused"
        );
        state.moving.store(true, Ordering::Relaxed);
        assert_eq!(
            restart_imu_request(
                &proto::ImuRestartParams {
                    expected: current,
                    confirmed: true,
                },
                &state
            )["accepted"],
            false
        );
    }

    /// **A new skill needs a duration and an existing one does not**, so a client may send one
    /// field. Without the fallback, changing a skill's command would silently reset its length.
    #[test]
    fn setting_a_skill_keeps_what_the_call_left_out() {
        let dir = tempfile::tempdir().expect("tempdir");
        let onnx = dir.path().join("bow.onnx");
        std::fs::write(&onnx, b"not really an onnx").expect("write");
        let (_cfg, state) = state_over("");
        let intents = Intents::default();

        // New, with no duration: refused, and it says why rather than guessing one.
        let bare = set_skill_request(
            &proto::SkillParams {
                name: "polite-bow".to_owned(),
                path: Some(onnx.display().to_string()),
                ..Default::default()
            },
            &state,
            &intents,
        );
        assert!(!bare.accepted);
        assert!(
            bare.reason.unwrap_or_default().contains("duration"),
            "the missing field is named"
        );

        let added = set_skill_request(
            &proto::SkillParams {
                name: "polite-bow".to_owned(),
                path: Some(onnx.display().to_string()),
                duration: Some(4.0),
                ..Default::default()
            },
            &state,
            &intents,
        );
        assert!(added.accepted, "{added:?}");

        // Now change only the command. The duration and the path must survive.
        let changed = set_skill_request(
            &proto::SkillParams {
                name: "polite-bow".to_owned(),
                command: Some([1.0, 0.0, 0.0]),
                ..Default::default()
            },
            &state,
            &intents,
        );
        assert!(changed.accepted, "{changed:?}");

        let written = params::Params::load(&state.config_path, false).expect("valid");
        let skill = written
            .policy
            .resolved_skills()
            .into_iter()
            .find(|s| s.name == "polite-bow")
            .expect("still there");
        assert_eq!(skill.duration, 4.0, "kept");
        assert_eq!(skill.command, [1.0, 0.0, 0.0], "changed");
        assert_eq!(skill.path.as_deref(), Some(onnx.as_path()), "kept");
    }

    /// **A path that is not there is refused now rather than reported degraded later.**
    /// The alternative is a robot that says it is unwell at every restart over a typo.
    #[test]
    fn a_skill_pointing_at_nothing_is_refused() {
        let (_cfg, state) = state_over("");
        let result = set_skill_request(
            &proto::SkillParams {
                name: "polite-bow".to_owned(),
                path: Some("/var/lib/robot/policies/nope.onnx".to_owned()),
                duration: Some(4.0),
                ..Default::default()
            },
            &state,
            &Intents::default(),
        );
        assert!(!result.accepted);
        assert!(result.reason.unwrap_or_default().contains("no such file"));
    }

    /// The two the daemon drives itself may not become table entries: an entry answering to
    /// either would shadow it with a network fed an all-zero command it never trained on.
    #[test]
    fn a_skill_cannot_take_a_name_the_daemon_drives() {
        let (_cfg, state) = state_over("");
        for name in ["ground_pick", "sit_toggle"] {
            let result = set_skill_request(
                &proto::SkillParams {
                    name: name.to_owned(),
                    duration: Some(4.0),
                    ..Default::default()
                },
                &state,
                &Intents::default(),
            );
            assert!(!result.accepted, "{name} was accepted");
        }
    }

    /// **`robot.skills` lists the built-ins separately**, because they are not table entries and
    /// a client that only read the table would conclude they do not exist.
    #[test]
    fn the_skills_report_names_the_daemon_driven_ones_apart() {
        let (_cfg, state) = state_over("");
        let report = skills_report(&state);

        assert!(
            report.skills.iter().any(|s| s.name == "roulade"),
            "the table has the configurable ones"
        );
        assert!(
            report.skills.iter().all(|s| !s.overridden),
            "nothing is overridden on a bare config"
        );
        assert!(
            !report.skills.iter().any(|s| s.name == "ground_pick"),
            "the scripted one is not a table entry"
        );
    }

    /// Removing something that was never configured is not a failure — asking twice must not
    /// look like one — and a skill the release ships comes back rather than vanishing.
    #[test]
    fn removing_a_skill_that_is_not_configured_says_so() {
        let (_cfg, state) = state_over("");
        let result = remove_skill_request(
            &proto::SkillNameParams {
                name: "polite-bow".to_owned(),
            },
            &state,
            &Intents::default(),
        );
        assert!(result.accepted, "not an error");
        assert!(result.reason.unwrap_or_default().contains("no configured"));
    }

    /// **A binding naming a skill this robot does not have is reported, not silently kept.**
    ///
    /// Pressing the button is otherwise the only way to find out, and a button that does nothing
    /// reads as a broken robot rather than a stale config. The skill somebody removed is the
    /// realistic way to arrive here, not a typo.
    #[test]
    fn a_binding_for_a_missing_skill_is_named() {
        let (_dir, state) = state_over("[pad]\nx = \"polite-bow\"\n");
        let report = pad_bindings_report(&state.config_path, &state);

        let x = report
            .bindings
            .iter()
            .find(|b| b.button == "x")
            .expect("x is bindable");
        assert_eq!(x.skill, "polite-bow");
        assert!(x.overridden, "it is not the default");
        assert!(
            x.error
                .as_deref()
                .unwrap_or_default()
                .contains("polite-bow"),
            "the name is in the reason: {:?}",
            x.error
        );

        // A button nobody touched is neither overridden nor in error.
        let a = report
            .bindings
            .iter()
            .find(|b| b.button == "a")
            .expect("a is bindable");
        assert!(!a.overridden);
        assert_eq!(a.error, None);
    }

    /// **`policies.skills` is not the list of names `robot.do` answers to**, and validating
    /// against it rejects two of the five the pad ships bound to. This is the test that caught
    /// it: `ground_pick` and `sit_toggle` have their own arm of the cascade rather than being
    /// config entries, so they are absent from `skills` while being perfectly good asks.
    #[test]
    fn the_daemon_driven_skills_count_as_skills() {
        let names = do_names(&PolicyNames {
            ground_pick: Some("alpha_ground_pick.onnx".to_owned()),
            sitstand: Some("alpha_sitstand.onnx".to_owned()),
            skills: vec!["roulade".to_owned()],
            ..Default::default()
        });
        assert_eq!(names, ["ground_pick", "sit_toggle", "roulade"]);

        // And a slot switched off takes its name away, because that robot really cannot sit.
        let without = do_names(&PolicyNames {
            ground_pick: None,
            sitstand: None,
            skills: vec!["roulade".to_owned()],
            ..Default::default()
        });
        assert_eq!(without, ["roulade"]);
    }

    /// **An unknown skill is refused with the list, before anything is written.**
    ///
    /// The whole reason this call is served by `robotd` rather than beside the rest of `pad.*` in
    /// `configd`: a refusal naming the real skills is worth much more than a dead button.
    #[test]
    fn binding_an_unknown_skill_is_refused_naming_the_real_ones() {
        let (_dir, state) = state_over("");
        let before = std::fs::read_to_string(state.config_path.clone()).expect("read");

        let result = bind_pad_request(
            &proto::PadBindParams {
                button: "x".to_owned(),
                skill: Some("nonsense".to_owned()),
            },
            &state,
        );

        assert!(!result.accepted, "{result:?}");
        let reason = result.reason.unwrap_or_default();
        assert!(reason.contains("nonsense"), "{reason}");
        assert!(
            reason.contains("roulade"),
            "names what it does have: {reason}"
        );
        assert_eq!(
            std::fs::read_to_string(&state.config_path).expect("read"),
            before,
            "nothing was written"
        );
    }

    /// A button this build does not have is refused with the five it does, the same shape a bad
    /// policy slot is.
    #[test]
    fn binding_an_unknown_button_names_the_real_ones() {
        let (_dir, state) = state_over("");
        let result = bind_pad_request(
            &proto::PadBindParams {
                button: "triangle".to_owned(),
                skill: Some("roulade".to_owned()),
            },
            &state,
        );
        assert!(!result.accepted);
        let reason = result.reason.unwrap_or_default();
        assert!(
            reason.contains("triangle") && reason.contains("dpad_down"),
            "{reason}"
        );
    }

    /// **An empty skill switches a button off; an absent one puts it back.** Two different
    /// wishes, and neither may be spelled the way the other is — the same three-state field
    /// `robot.loadPolicy` uses for a path.
    #[test]
    fn an_empty_skill_is_off_and_an_absent_one_is_the_default() {
        let (_dir, state) = state_over("");

        let off = bind_pad_request(
            &proto::PadBindParams {
                button: "x".to_owned(),
                skill: Some(String::new()),
            },
            &state,
        );
        assert!(off.accepted, "{off:?}");
        assert_eq!(
            params::edit::pad_bindings(&state.config_path).unwrap().x,
            "",
            "switched off"
        );

        let back = bind_pad_request(
            &proto::PadBindParams {
                button: "x".to_owned(),
                skill: None,
            },
            &state,
        );
        assert!(back.accepted, "{back:?}");
        assert_eq!(
            params::edit::pad_bindings(&state.config_path).unwrap().x,
            "roulade",
            "back to what the robot ships with"
        );
    }

    /// Asking for what is already there does no work and says so, like `policy reset` on an
    /// untouched slot. A write would be a file change with nothing behind it.
    #[test]
    fn binding_what_is_already_bound_writes_nothing() {
        let (_dir, state) = state_over("");
        let result = bind_pad_request(
            &proto::PadBindParams {
                button: "x".to_owned(),
                skill: Some("roulade".to_owned()),
            },
            &state,
        );
        assert!(result.accepted);
        assert!(
            result.reason.unwrap_or_default().contains("already"),
            "an acceptance that queued no work"
        );
    }

    /// The limp-fall pose ramp: starts where the robot landed, ends at the standing pose,
    /// and reports itself finished rather than pinning at the end — the state machine reads
    /// `None` as "hand back to the policy".
    #[test]
    fn the_limp_fall_pose_ramp_ends_at_the_standing_pose() {
        let landed = [0.7; NUM_JOINTS];
        let over = Duration::from_secs(1);
        let since = Instant::now();
        let posing = LimpFall::Posing {
            from: landed,
            since,
        };

        let start = posing.pose_target(since, over).expect("t = 0");
        assert_eq!(start, landed, "the ramp starts from where the robot landed");

        let half = posing
            .pose_target(since + over / 2, over)
            .expect("mid-ramp");
        for (i, value) in half.iter().enumerate() {
            let expected = landed[i] + (DEFAULT_POSITION[i] - landed[i]) * 0.5;
            assert!((value - expected).abs() < 1e-9);
        }

        assert!(
            posing.pose_target(since + over, over).is_none(),
            "a finished ramp is None, not the endpoint held forever"
        );
    }

    /// Only the posing phase has a ramp. Asking the limp phase for one must not hand back
    /// a target — that phase follows the joints down, it does not drive them anywhere.
    #[test]
    fn only_the_posing_phase_ramps() {
        let over = Duration::from_secs(1);
        let now = Instant::now();
        assert!(LimpFall::Idle.pose_target(now, over).is_none());
        assert!(
            LimpFall::Limp {
                since: now,
                landing: Landing::default(),
            }
            .pose_target(now, over)
            .is_none()
        );
    }

    /// The landing detector. The limp ends when the robot has been still for the full hold,
    /// not on the first quiet sample — a robot tumbling over passes through instants of
    /// near-zero rate on the way, and ending the limp on one of those is landing stiff
    /// after all.
    #[test]
    fn the_landing_needs_the_robot_to_stay_still() {
        let period = Duration::from_millis(20);
        let held = Duration::from_millis(60);
        let mut landing = Landing::default();

        // Still, but not for long enough yet.
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        // One tumbling sample restarts the count from zero.
        assert!(!landing.observe(Some(4.0), period, 1.0, held));
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(
            landing.observe(Some(0.1), period, 1.0, held),
            "three ticks still"
        );
    }

    /// A tick with no fresh sample is not evidence of stillness. A robot nobody can read is
    /// not a robot anybody has seen stop moving, and a bad bus must not end the limp.
    #[test]
    fn a_blind_tick_is_not_a_landing() {
        let period = Duration::from_millis(20);
        let held = Duration::from_millis(60);
        let mut landing = Landing::default();

        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(
            !landing.observe(None, period, 1.0, held),
            "blind, not still"
        );
        assert!(
            !landing.observe(Some(0.1), period, 1.0, held),
            "counting again"
        );
    }

    /// Limp-fall ships OFF (the default gait has no standing network to hand back to), and
    /// switched on it must refuse a fallen robot nothing.
    ///
    /// This is the contract that answers "I booted it face-down and pressed Start": enable
    /// and init are never refused for gravity, whatever the mode is set to.
    #[test]
    fn limp_fall_ships_off_and_refuses_nothing() {
        let mut params = Params::default();
        assert!(
            !params.safety.limp_fall,
            "off by default: velstand loads no standing policy"
        );
        params.safety.limp_fall = true;

        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());
        let id = || proto::Id::Number(1);
        s.fallen.store(true, Ordering::Relaxed);

        let enabled: proto::IntentResult = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotEnable(proto::EnableParams {
                on: true,
                toggle: false,
                stand_request_id: None,
            }),
        )
        .result_as()
        .unwrap();
        assert!(
            enabled.accepted,
            "Start on a robot lying on the floor is how someone asks it to stand up"
        );
        assert!(intents.enabled());

        let init: proto::IntentResult = dispatch(&s, &intents, id(), &proto::Call::RobotInit)
            .result_as()
            .unwrap();
        assert!(init.accepted, "nor may init refuse for gravity");
    }

    #[test]
    fn trial_enable_reports_refusal_before_home_but_disable_always_works() {
        let mut params = Params::default();
        params.policy.profile = params::PolicyProfile::Hd1910WalkV2;
        let state = RobotState::new(&params, Path::new("/test/robotd.toml"), false, false);
        let intents = Arc::new(Intents::new());
        let ask = |on| -> proto::IntentResult {
            dispatch(
                &state,
                &intents,
                proto::Id::Number(1),
                &proto::Call::RobotEnable(proto::EnableParams {
                    on,
                    toggle: false,
                    stand_request_id: None,
                }),
            )
            .result_as()
            .unwrap()
        };
        assert!(!ask(true).accepted);
        assert!(!intents.enabled());
        assert!(ask(false).accepted);
        state.homed.store(true, Ordering::Relaxed);
        state.imu_ready.store(true, Ordering::Relaxed);
        state.fallen.store(false, Ordering::Relaxed);
        assert!(ask(true).accepted);
        state.imu_ready.store(false, Ordering::Relaxed);
        assert!(!ask(true).accepted);
        assert!(ask(false).accepted);
        assert!(!intents.enabled());
    }

    /// The theremin ships **off**, and the refusal has to name the switch.
    ///
    /// The switch and a silent depth stream are different problems with the same symptom, and
    /// they used to share one message. Now that off is the default, that message would send
    /// every first-time player to inspect a `tofd` that is running perfectly.
    #[test]
    fn a_switched_off_theremin_names_the_switch_and_not_tofd() {
        let ask = |params: &Params| -> proto::ThereminResult {
            let mut s = RobotState::new(
                params,
                std::path::Path::new("/test/robotd.toml"),
                false,
                false,
            );
            // A voice, which `RobotState::new` decides by looking for wavs on disk: a test
            // machine has no bank, and without this every answer here is "no voice to play in".
            s.has_voice = true;
            dispatch(
                &s,
                &Arc::new(Intents::new()),
                proto::Id::Number(1),
                &proto::Call::RobotTheremin(proto::ThereminParams { active: true }),
            )
            .result_as()
            .expect("a theremin answer")
        };

        let params = Params::default();
        assert!(!params.theremin.enabled, "the theremin ships off");
        let refused = ask(&params);
        assert!(!refused.accepted);
        let reason = refused.reason.expect("a refusal says why");
        assert!(reason.contains("[theremin] enabled"), "{reason}");
        assert!(!reason.contains("tofd"), "not tofd's fault: {reason}");

        // Switched on, and the honest complaint becomes the one about depth — `theremin_ready`
        // is published by the loop, which is not running under a dispatch test.
        let mut on = Params::default();
        on.theremin.enabled = true;
        let refused = ask(&on);
        assert!(!refused.accepted);
        let reason = refused.reason.expect("a refusal says why");
        assert!(reason.contains("tofd"), "{reason}");
    }

    fn state() -> RobotState {
        RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        )
    }

    /// A poweroff that powers nothing off — the loop under test must never reach the real
    /// one, and a test that wants to observe the call builds its own counter.
    fn noop_poweroff() -> PowerOff {
        Arc::new(|| {})
    }

    /// Mark the loop as having just ticked, `ticks` times.
    fn ticked(s: &RobotState, ticks: u64) {
        s.ticks.store(ticks, Ordering::Relaxed);
        s.last_tick_us
            .store(s.started.elapsed().as_micros() as u64, Ordering::Relaxed);
    }

    /// Before the loop has run, health must be false. Claiming readiness early would let an
    /// update commit against a robot that never actually started.
    #[test]
    fn not_healthy_until_the_loop_has_ticked() {
        let s = state();
        assert!(!s.health().healthy);
        assert!(s.health().reason.unwrap().contains("not completed a cycle"));

        ticked(&s, 1);
        assert!(s.health().healthy);
    }

    /// **The point of slice 1.** A loop that ticked once and then wedged must report
    /// unhealthy, not stay healthy forever on the strength of that one tick. This is what
    /// the updater's auto-rollback actually gates on.
    /// `robot.setMode` is accepted, refused or a no-op — and never a parse error.
    ///
    /// The refusals are what this test is for. A robot with no policy has nothing to switch
    /// between, and a mode nobody has heard of must come back naming the two that exist rather
    /// than as a decode failure the caller cannot act on.
    #[test]
    fn setting_the_mode_accepts_refuses_and_says_which() {
        let params = Params::default();
        assert_eq!(params.policy.mode, Mode::Walk, "the shipped default");
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());
        let id = || proto::Id::Number(1);
        let set = |mode: &str| -> proto::IntentResult {
            dispatch(
                &s,
                &intents,
                id(),
                &proto::Call::RobotSetMode(proto::SetModeParams {
                    mode: mode.to_owned(),
                }),
            )
            .result
            .expect("a result")
            .as_object()
            .map(|o| serde_json::from_value(serde_json::Value::Object(o.clone())).expect("shape"))
            .expect("an object")
        };

        // Default params name a walking bundle, so there is something to switch between.
        assert!(set("roller").accepted, "a real mode is accepted");
        assert_eq!(
            intents.take_mode_switch(),
            Some(mode_code(Mode::Roller)),
            "the loop is the thing that switches; dispatch only queues it"
        );

        // The same mode is an acceptance, not a refusal: the caller asked for a state.
        assert!(set("walk").accepted);
        assert_eq!(intents.take_mode_switch(), Some(mode_code(Mode::Walk)));

        let refused = set("hovercraft");
        assert!(!refused.accepted);
        let reason = refused.reason.unwrap_or_default();
        assert!(
            reason.contains("walk") && reason.contains("roller"),
            "{reason}"
        );
        assert_eq!(
            intents.take_mode_switch(),
            None,
            "a refused switch must not reach the loop"
        );

        // A robot with no policy at all: nothing to switch between, and saying so beats homing
        // the robot for a swap that would load nothing.
        let mut bare = Params::default();
        bare.policy.enabled = false;
        let s = RobotState::new(
            &bare,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let response = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotSetMode(proto::SetModeParams {
                mode: "roller".to_owned(),
            }),
        );
        let result: proto::IntentResult =
            serde_json::from_value(response.result.expect("a result")).expect("shape");
        assert!(!result.accepted);
        assert!(
            result.reason.unwrap_or_default().contains("no policy"),
            "the reason must name the cause"
        );
    }

    /// Roller mode has no standing network, and the published set must say so.
    ///
    /// This is the reason the names are swapped as a set rather than left at what startup
    /// resolved: `dispatch` refuses a `robot.do` for a skill whose slot is `None`, so a stale set
    /// would have the robot accepting a kick in a mode with no kick network — or refusing the
    /// crouch that roller mode does have.
    #[test]
    fn the_published_policy_names_are_one_modes_answer() {
        let mut walking = Params::default();
        walking.policy.stand = Some(PathBuf::from("/srv/alpha_stand.onnx"));
        let walk = PolicyNames::of(&walking.policy.resolved());
        assert!(walk.stand.is_some(), "walking can carry a standing network");

        let mut rolling = Params::default();
        rolling.policy.mode = Mode::Roller;
        let roller = PolicyNames::of(&rolling.policy.resolved());
        assert!(
            roller.stand.is_none(),
            "roller mode loads no standing network"
        );
        assert_ne!(
            walk.walk, roller.walk,
            "the driving network differs by mode"
        );
        assert_ne!(
            walk.ground_pick, roller.ground_pick,
            "the ground-pick slot holds the crouch in roller mode"
        );

        // Disabled means every slot empty, which is what `robot.subscribe` reports as "no policy
        // configured" rather than as a load failure.
        let mut off = Params::default();
        off.policy.enabled = false;
        let none = PolicyNames::of(&off.policy.resolved());
        assert!(none.walk.is_none() && none.skills.is_empty());
    }

    #[test]
    fn a_stalled_loop_reports_unhealthy() {
        // A short window so the test does not sleep for the real 500 ms default. Two
        // periods at 50 Hz is 40 ms.
        let mut params = Params::default();
        params.update_gate.stall_periods = 2;
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );

        s.ticks.store(1, Ordering::Relaxed);
        // Last tick stamped at time zero while `started` keeps advancing — the shape of a
        // loop that stopped.
        s.last_tick_us.store(0, Ordering::Relaxed);
        std::thread::sleep(Duration::from_millis(60));

        let health = s.health();
        assert!(!health.healthy);
        assert!(
            health.reason.as_deref().unwrap().contains("stalled"),
            "{:?}",
            health.reason
        );
    }

    /// **Regression.** The stall check must not fire on ordinary scheduler jitter.
    ///
    /// It was originally three periods — 60 ms at 50 Hz — which a loaded machine exceeds
    /// routinely. That failed the gate test outright, and on a board it would report a
    /// perfectly good release unhealthy and roll it back: exactly the false positive the
    /// health gate exists not to produce. Stall detects a *wedged* loop; `min_achieved_hz`
    /// owns degradation, and conflating them makes both worse.
    #[test]
    fn a_late_tick_is_not_a_stalled_loop() {
        let s = state();
        let params = Params::default();
        s.ticks.store(100, Ordering::Relaxed);

        // 100 ms late: five whole periods, far past anything the old threshold tolerated,
        // and still nowhere near a loop that has died.
        let late_by = Duration::from_millis(100);
        assert!(
            late_by.as_micros() as u64 > params.period().as_micros() as u64 * 3,
            "the jitter under test must exceed the old three-period threshold"
        );
        let now_us = s.started.elapsed().as_micros() as u64;
        s.last_tick_us.store(
            now_us.saturating_sub(late_by.as_micros() as u64),
            Ordering::Relaxed,
        );

        let health = s.health();
        assert!(
            health.healthy,
            "a merely late loop must stay healthy, got {:?}",
            health.reason
        );
    }

    /// A loop running at 60% of target is alive and answers every request. Rate is the only
    /// thing that distinguishes it from a healthy one.
    #[test]
    fn a_slow_loop_reports_unhealthy() {
        let s = state();
        ticked(&s, 100);
        s.achieved_hz.store(30.0f64.to_bits(), Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        let reason = health.reason.unwrap();
        assert!(reason.contains("30.0"), "{reason}");
        assert!(reason.contains("45.0"), "{reason}");
    }

    /// The rate is unknown until the first window closes, and unknown must not read as
    /// failing — otherwise every startup would report unhealthy for its first second and the
    /// update gate would roll back a perfectly good release.
    #[test]
    fn an_unmeasured_rate_is_not_treated_as_a_slow_one() {
        let s = state();
        ticked(&s, 5);
        assert_eq!(s.achieved_hz.load(Ordering::Relaxed), 0);
        assert!(s.health().healthy);
    }

    /// One dropped transaction is ordinary; a sustained run of them means the bus is gone,
    /// and a robot that cannot read its own joints is not healthy whatever the loop rate.
    #[test]
    fn sustained_bus_failures_report_unhealthy() {
        let s = state();
        ticked(&s, 100);
        s.consecutive_errors.store(9, Ordering::Relaxed);
        assert!(
            s.health().healthy,
            "9 errors is under the default floor of 10"
        );

        s.consecutive_errors.store(10, Ordering::Relaxed);
        let health = s.health();
        assert!(!health.healthy);
        assert!(health.reason.unwrap().contains("consecutive"));
    }

    /// `--unhealthy` must win over a healthy loop: it exists to exercise rollback.
    #[test]
    fn forced_unhealthy_overrides_a_running_loop() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            true,
            false,
        );
        ticked(&s, 100);
        assert!(!s.health().healthy);
        assert!(s.health().reason.unwrap().contains("--unhealthy"));
    }

    #[test]
    fn safe_to_restart_unless_forced_busy() {
        assert!(state().safe_to_restart().safe);
        let leased = state();
        leased.servo_session_active.store(true, Ordering::Release);
        let leased = leased.safe_to_restart();
        assert!(!leased.safe);
        assert!(leased.reason.unwrap().contains("servo-maintenance"));
        let busy = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            true,
        )
        .safe_to_restart();
        assert!(!busy.safe);
        assert!(busy.reason.unwrap().contains("--busy"));
    }

    /// Every method must come back off `dispatch` in the shape the updater parses.
    ///
    /// The health tests call `state.health()` directly, which type-checks but says nothing
    /// about what goes over the socket — `dispatch` could answer with a completely different
    /// JSON shape and they would all still pass. `tests/updater_gate.rs` catches that
    /// against a live process; this runs in microseconds and fails on the exact method.
    #[test]
    fn dispatch_answers_every_method_in_the_typed_shape() {
        let s = state();
        ticked(&s, 1);
        let id = || proto::Id::Number(1);

        let health: proto::HealthResult =
            dispatch(&s, &Intents::new(), id(), &proto::Call::RobotHealth)
                .result_as()
                .expect("robot.health must deserialize as HealthResult");
        assert!(health.healthy);

        let safe: proto::SafeToRestartResult =
            dispatch(&s, &Intents::new(), id(), &proto::Call::RobotSafeToRestart)
                .result_as()
                .expect("robot.safeToRestart must deserialize as SafeToRestartResult");
        assert!(safe.safe);

        let session: proto::SessionActiveResult = dispatch(
            &s,
            &Intents::new(),
            id(),
            &proto::Call::RobotRemoteSessionActive,
        )
        .result_as()
        .expect("robot.remoteSessionActive must deserialize as SessionActiveResult");
        assert!(!session.active);

        let mode: proto::ModeResult = dispatch(&s, &Intents::new(), id(), &proto::Call::RobotMode)
            .result_as()
            .expect("robot.mode must deserialize as ModeResult");
        assert_eq!(mode.mode, "walk");
    }

    /// `robot.look` is a promise with two halves: the head actually moves (the intent is
    /// set), and the answer names the joints it moves to — so a client can hold the gaze by
    /// resending them as `robot.head`. A left-of-robot target must come back with a
    /// left-turning yaw, or the IK's sign conventions broke between the crate and the wire.
    #[test]
    fn robot_look_moves_the_head_and_answers_with_the_joints() {
        let intents = Intents::new();
        let state = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let look: proto::LookResult = dispatch(
            &state,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLook(proto::LookParams {
                x: 0.5,
                y: 0.5,
                z: 0.0,
                neck_pitch: 0.1,
            }),
        )
        .result_as()
        .expect("robot.look must answer with a LookResult");

        assert!(!look.clamped, "an ahead-left point is well inside reach");
        assert!(look.head.head_yaw > 0.2, "left target, leftward yaw");
        assert!((look.head.neck_pitch - 0.1).abs() < 1e-9, "posture is held");

        let sent = intents.snapshot().command.head;
        assert_eq!(
            sent,
            [
                look.head.neck_pitch,
                look.head.head_pitch,
                look.head.head_yaw,
                look.head.head_roll
            ],
            "the answer must be exactly what the head was sent"
        );
    }

    /// `robotctl quack` exists to answer "which duck am I talking to", and it answers by
    /// making a noise. A robot that cannot make one must say so — accepting the call and
    /// staying silent inverts the answer, sending whoever asked off to look for a duck they
    /// were already connected to.
    #[test]
    fn robot_sound_is_refused_by_a_robot_with_no_voice() {
        let intents = Intents::new();
        let id = || proto::Id::Number(1);
        let quack = || {
            proto::Call::RobotSound(proto::SoundParams {
                tag: proto::SoundTag::Chirp,
                hold: None,
            })
        };

        // Audio off: the robot is quiet by configuration, and says so.
        let mut params = Params::default();
        params.audio.enabled = false;
        let mute = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let refused: proto::IntentResult = dispatch(&mute, &intents, id(), &quack())
            .result_as()
            .unwrap();
        assert!(!refused.accepted);
        assert!(refused.reason.is_some(), "a refusal must say why");
        assert!(intents.take_sounds().is_empty(), "a refusal must not queue");

        // Audio on, but the bank never rendered (`ensure-bank` failed, which the
        // postinstall downgrades to a warning): same silence, so the same answer.
        let empty = std::env::temp_dir().join(format!("bank-empty-{}", std::process::id()));
        std::fs::create_dir_all(&empty).unwrap();
        let mut params = Params::default();
        params.audio.bank = empty.clone();
        let bankless = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let refused: proto::IntentResult = dispatch(&bankless, &intents, id(), &quack())
            .result_as()
            .unwrap();
        assert!(!refused.accepted, "an empty bank is a robot with no voice");

        // A rendered bank: accepted, and actually queued for the loop to play.
        std::fs::create_dir_all(empty.join("chirp")).unwrap();
        std::fs::write(empty.join("chirp/chirp_a.wav"), b"RIFF").unwrap();
        let voiced = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let accepted: proto::IntentResult = dispatch(&voiced, &intents, id(), &quack())
            .result_as()
            .unwrap();
        assert!(accepted.accepted);
        assert_eq!(intents.take_sounds(), vec![proto::SoundTag::Chirp]);
        std::fs::remove_dir_all(&empty).ok();
    }

    /// A skill whose network was never configured is refused at the door with a reason —
    /// not queued for a loop that would silently drop it. And a configured one is queued:
    /// the request must reach the intents for the loop to take.
    #[test]
    fn robot_do_refuses_what_is_not_configured_and_queues_what_is() {
        let s = state(); // default params: every walk-mode skill configured
        let intents = Intents::new();
        let id = || proto::Id::Number(1);
        // Driving through a confirmed balance handoff leaves static HOME false.
        intents.set_enabled(true);
        assert!(!s.homed.load(Ordering::Acquire));
        s.skills_ready.store(true, Ordering::Release);

        let accepted: proto::IntentResult = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "ground_pick".into(),
            }),
        )
        .result_as()
        .unwrap();
        assert!(accepted.accepted);
        assert!(
            intents.take_skills().ground_pick,
            "the request must be queued"
        );
        let roll: proto::IntentResult = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "roulade".into(),
            }),
        )
        .result_as()
        .unwrap();
        assert!(roll.accepted);
        let roll_index = s
            .policies
            .load()
            .skills
            .iter()
            .position(|name| name == "roulade")
            .unwrap();
        assert_eq!(
            intents.take_skills().requested().collect::<Vec<_>>(),
            vec![roll_index]
        );

        // A skill switched off with the `"none"` sentinel is a robot without it; asking must
        // refuse, not queue — and the refusal names what this robot *does* have, since the set
        // is config and a client cannot assume it.
        let mut params = Params::default();
        params.policy.skills = vec![params::SkillDef {
            name: "kick_left".into(),
            path: Some(PathBuf::from("none")),
            duration: 0.5,
            chain: false,
            ..Default::default()
        }];
        let unconfigured = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        unconfigured.skills_ready.store(true, Ordering::Release);
        let refused: proto::IntentResult = dispatch(
            &unconfigured,
            &intents,
            id(),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "kick_left".into(),
            }),
        )
        .result_as()
        .unwrap();
        assert!(!refused.accepted);
        let reason = refused.reason.unwrap();
        assert!(reason.contains("roulade"), "names what it has: {reason}");
        assert_eq!(intents.take_skills().skills, 0, "a refusal must not queue");

        // A fall never refuses a skill: `fallen` is a report, not a wall. Refusing here is
        // how a robot ends up unable to do the thing that would have righted it.
        s.fallen.store(true, Ordering::Relaxed);
        let down: proto::IntentResult = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "sit_toggle".into(),
            }),
        )
        .result_as()
        .unwrap();
        assert!(down.accepted, "fallen must not refuse a skill");
        assert!(intents.take_skills().sit_toggle);
    }

    /// The pose and mouth intents land in their slots like move and head do — including via
    /// the notification path, which is how they actually arrive at 50 Hz.
    #[test]
    fn pose_and_mouth_intents_reach_their_slots() {
        let intents = Intents::new();
        assert!(apply_intent(
            &RobotState::new(
                &Params::default(),
                std::path::Path::new("/test/robotd.toml"),
                false,
                false,
            ),
            &intents,
            &proto::Call::RobotPose(proto::PoseParams {
                z: -0.01,
                roll: 0.1,
                pitch: -0.2,
                active: true,
            }),
        ));
        assert!(apply_intent(
            &RobotState::new(
                &Params::default(),
                std::path::Path::new("/test/robotd.toml"),
                false,
                false,
            ),
            &intents,
            &proto::Call::RobotMouth(proto::MouthParams { open: 0.5 }),
        ));

        let snap = intents.snapshot();
        assert_eq!(snap.pose.body, [-0.01, 0.1, -0.2]);
        assert!(snap.pose.active);
        assert_eq!(snap.mouth, 0.5);
    }

    /// `robot.shutdown` on a robot that cannot sit (no policy driving) cuts torque and
    /// powers off — the request must never be silently lost. The sit-first path needs a
    /// policy and therefore ONNX Runtime, so it is exercised on a board rather than here.
    #[tokio::test(start_paused = true)]
    async fn a_shutdown_request_without_a_sit_cuts_torque_and_powers_off() {
        let mut params = fake_params();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_shutdown();

        let powered = Arc::new(AtomicBool::new(false));
        let observed = Arc::clone(&powered);
        let poweroff: PowerOff = Arc::new(move || observed.store(true, Ordering::Relaxed));

        // The battery must read as healthy, or this would also exercise the empty-pack path.
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            FakeIo::at(DEFAULT_POSITION),
            loop_state,
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            poweroff,
        ));

        let deadline = Instant::now() + Duration::from_secs(5);
        while !powered.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert!(
            powered.load(Ordering::Relaxed),
            "poweroff must have been asked for"
        );
    }

    /// **Nothing powers the joints again after the poweroff has been asked for.**
    ///
    /// The report from a board: Select held, the robot sat, and then either stood back up before
    /// the board went dark or went dark with its legs locked. Two causes, one guard: the
    /// sit-complete tick cut torque and set `Limp` with the enabled flag already snapshotted as
    /// `true`, so the "limp and enabled" block later in the same tick turned torque straight back
    /// on and started the home ramp. That block needs a loaded controller, which needs ONNX
    /// Runtime, so it is exercised on a board; `robot.init`, the other way to power a limp robot,
    /// is checked here — it must not either.
    #[tokio::test(start_paused = true)]
    async fn a_powered_off_robot_is_not_stood_up_again() {
        let params = fake_params();
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);
        intents.request_shutdown();

        let powered = Arc::new(AtomicBool::new(false));
        let observed = Arc::clone(&powered);
        let poweroff: PowerOff = Arc::new(move || observed.store(true, Ordering::Relaxed));

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = FakeIo::at(DEFAULT_POSITION);
            control_loop(
                Borrowed(&mut io),
                loop_state,
                loop_intents,
                params,
                PathBuf::from("/nonexistent/robotd.toml"),
                Duration::from_millis(2),
                poweroff,
            )
            .await;
            tx.send((io.torque, io.torque_writes)).unwrap();
        });

        let deadline = Instant::now() + Duration::from_secs(5);
        while !powered.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(powered.load(Ordering::Relaxed), "poweroff was asked for");

        // Somebody presses the button that stands a limp robot up.
        intents.request_init();
        let ticks = s.ticks.load(Ordering::Relaxed);
        while s.ticks.load(Ordering::Relaxed) < ticks + 10 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (torque, writes) = rx.recv().unwrap();
        assert_eq!(
            torque,
            Some(false),
            "torque is off at power off and stays off"
        );
        assert_eq!(
            writes, 1,
            "one write: the cut. Anything more powered the joints again"
        );
    }

    /// `FakeIo` by reference, so a test can read what the loop did to it after the loop ends.
    struct Borrowed<'a, T>(&'a mut T);
    impl<T: RobotIo> RobotIo for Borrowed<'_, T> {
        fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
            self.0.read()
        }
        fn write(&mut self, t: &duck_control::JointTargets) -> duck_control::io::Result<()> {
            self.0.write(t)
        }
        fn set_gain(&mut self, kp: u16) -> duck_control::io::Result<()> {
            self.0.set_gain(kp)
        }
        fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
            self.0.set_torque(on)
        }
        fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
            self.0.reboot(id)
        }
        fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
            self.0.slow_sensors()
        }
    }

    /// **A change to a network that is not driving does not move the robot.**
    ///
    /// The report from a board: `policy load walk <file>`, a walk, a sit, `policy reset walk` —
    /// and the robot ramped to home and stood up. The `sitstand` network had the robot and the
    /// reset did not touch it. Only a change to the file behind the network that is running is a
    /// reason to go home first.
    #[test]
    fn resetting_a_slot_that_is_not_driving_does_not_disturb() {
        let mut overridden = Params::default().policy;
        overridden.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let before = overridden.resolved();
        let mut reset = overridden.clone();
        reset.set_slot(Slot::Walk, None);
        let after = reset.resolved();
        assert_ne!(
            before.walk, after.walk,
            "the fixture must change the walk file"
        );
        let change = intents::PolicyChange::Slot {
            slot: Slot::Walk,
            path: None,
        };

        assert!(
            !change_disturbs(Some(&Driving::SitStand), &change, &before, &after),
            "a seated robot keeps sitting through a walk reset"
        );
        assert!(
            !change_disturbs(Some(&Driving::Stand), &change, &before, &after),
            "a standing robot keeps standing through a walk reset"
        );
        assert!(
            change_disturbs(Some(&Driving::Walk), &change, &before, &after),
            "a walking robot is running the file being replaced"
        );
        assert!(
            !change_disturbs(None, &change, &before, &after),
            "nothing driving, nothing to protect"
        );
    }

    /// The whole-robot reset compares every slot, and still only the driving one decides.
    #[test]
    fn a_whole_reset_disturbs_only_through_the_driving_slot() {
        let mut overridden = Params::default().policy;
        overridden.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        overridden.set_slot(Slot::Roulade, Some(PathBuf::from("/srv/roll.onnx")));
        let before = overridden.resolved();
        let after = Params::default().policy.resolved();

        assert!(!change_disturbs(
            Some(&Driving::SitStand),
            &intents::PolicyChange::ResetAll,
            &before,
            &after
        ));
        assert!(change_disturbs(
            Some(&Driving::Walk),
            &intents::PolicyChange::ResetAll,
            &before,
            &after
        ));
        // The roulade slot feeds the skill list, and a skill is addressed by its index in that
        // list — so a reset that changes the list is a change to whichever skill is running.
        assert!(change_disturbs(
            Some(&Driving::Skill("kick_left".into())),
            &intents::PolicyChange::ResetAll,
            &before,
            &after
        ));
    }

    /// A skill is addressed by its index in the skill list, so any change to the list is a
    /// change to the skill running — even one that only adds an entry after it.
    #[test]
    fn a_changed_skill_list_disturbs_a_running_skill() {
        let before = Params::default().policy.resolved();
        let with_bow = params::PolicyParams {
            skills: vec![params::SkillDef {
                name: "polite-bow".into(),
                path: Some(PathBuf::from("/srv/bow.onnx")),
                duration: 4.0,
                ..Default::default()
            }],
            ..Default::default()
        };
        let after = with_bow.resolved();
        assert_ne!(before.skills, after.skills, "the fixture must add a skill");
        let change = intents::PolicyChange::Slot {
            slot: Slot::Walk,
            path: None,
        };

        assert!(change_disturbs(
            Some(&Driving::Skill("kick_left".into())),
            &change,
            &before,
            &after
        ));
        assert!(
            !change_disturbs(Some(&Driving::Walk), &change, &before, &after),
            "and a gait does not care about the skill list"
        );
    }

    /// A reload cannot read its effect off the paths — same names, maybe different bytes — so it
    /// disturbs whatever is in motion, and nothing when nothing is.
    #[test]
    fn a_reload_disturbs_whatever_is_driving() {
        let cfg = Params::default().policy.resolved();
        for moving in [
            Driving::Walk,
            Driving::Stand,
            Driving::SitStand,
            Driving::GroundPick,
        ] {
            assert!(
                change_disturbs(Some(&moving), &intents::PolicyChange::Reload, &cfg, &cfg),
                "{moving} is in motion"
            );
        }
        assert!(!change_disturbs(
            None,
            &intents::PolicyChange::Reload,
            &cfg,
            &cfg
        ));
    }

    /// **`robotctl policy update` on a seated robot must not stand it up.** The update ends in a
    /// reload; the reload found the sitstand network driving and went home first — which is the
    /// stand-up. A seated robot is parked, and no change moves it: the swap happens in place and
    /// the seat carries across.
    #[test]
    fn nothing_disturbs_a_seated_robot() {
        let before = Params::default().policy.resolved();
        let mut other = Params::default().policy;
        other.sitstand = Some(std::path::PathBuf::from("/srv/other_sitstand.onnx"));
        let after = other.resolved();
        assert_ne!(before.sitstand, after.sitstand);

        for change in [
            intents::PolicyChange::Reload,
            intents::PolicyChange::ResetAll,
            intents::PolicyChange::Slot {
                slot: Slot::SitStand,
                path: Some(std::path::PathBuf::from("/srv/other_sitstand.onnx")),
            },
        ] {
            assert!(
                !change_disturbs(Some(&Driving::Seated), &change, &before, &after),
                "{} under a seated robot swaps in place",
                describe_change(&change)
            );
        }
        // And the same network in motion — the rise — still goes home first.
        assert!(change_disturbs(
            Some(&Driving::SitStand),
            &intents::PolicyChange::Reload,
            &before,
            &before
        ));
    }

    /// Loading the same file a slot already resolves to changes nothing, whoever is driving.
    #[test]
    fn a_change_to_the_same_file_disturbs_nothing() {
        let cfg = Params::default().policy.resolved();
        let change = intents::PolicyChange::Slot {
            slot: Slot::Walk,
            path: Some(cfg.walk.clone()),
        };
        assert!(!change_disturbs(Some(&Driving::Walk), &change, &cfg, &cfg));
    }

    /// Subscribing answers with the policy this process is running.
    ///
    /// Sent once, in the acknowledgement, rather than on every frame: it cannot change while
    /// the process lives, and two strings per tick on the control thread is a cost paid fifty
    /// times a second for an answer that never differs.
    #[test]
    fn subscribing_names_the_policy() {
        let mut params = Params::default();
        params.policy.enabled = true;
        params.policy.walk = Some("/opt/robot/releases/7/alpha_walking.onnx".into());
        params.policy.stand = Some("/opt/robot/releases/7/alpha_stand.onnx".into());
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));

        let result: proto::SubscribeResult = dispatch(
            &s,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::RobotSubscribe(proto::SubscribeParams { hz: Some(10) }),
        )
        .result_as()
        .expect("robot.subscribe must deserialize as SubscribeResult");

        assert!(result.accepted);
        // File names, not paths: the directory is what `robotctl version` reports, and the
        // name is the part that differs between two builds someone is comparing.
        assert_eq!(result.walk.as_deref(), Some("alpha_walking.onnx"));
        assert_eq!(result.stand.as_deref(), Some("alpha_stand.onnx"));
        assert_eq!(result.unavailable, None);
    }

    /// A policy that was wanted and would not load is a different situation from one that was
    /// never wanted, and both end up as `policy: "held"` on the stream. The acknowledgement is
    /// where they are told apart.
    #[test]
    fn subscribing_distinguishes_no_policy_from_a_broken_one() {
        let mut params = Params::default();
        params.policy.enabled = false;
        let disabled = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let result: proto::SubscribeResult = dispatch(
            &disabled,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::RobotSubscribe(proto::SubscribeParams::default()),
        )
        .result_as()
        .unwrap();
        assert_eq!(result.walk, None);
        assert!(
            result
                .unavailable
                .as_deref()
                .is_some_and(|u| u.contains("no policy configured")),
            "{:?}",
            result.unavailable
        );

        params.policy.enabled = true;
        let broken = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        broken
            .policy_error
            .store(Some(Arc::new("ONNX Runtime not loadable".to_owned())));
        let result: proto::SubscribeResult = dispatch(
            &broken,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::RobotSubscribe(proto::SubscribeParams::default()),
        )
        .result_as()
        .unwrap();
        // The name it tried is still reported: "which policy failed" is the question.
        assert!(result.walk.is_some(), "{result:?}");
        assert!(
            result
                .unavailable
                .as_deref()
                .is_some_and(|u| u.contains("ONNX Runtime not loadable")),
            "{:?}",
            result.unavailable
        );
    }

    /// `update.*` is a valid call that this daemon does not serve. It must be refused with a
    /// message naming the right daemon, not answered with something invented.
    #[test]
    fn calls_belonging_to_updaterd_are_refused() {
        let s = state();
        let response = dispatch(
            &s,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::Status,
        );
        let error = response.error.expect("update.status must be refused");
        assert_eq!(error.code, proto::code::METHOD_NOT_FOUND);
        assert!(error.message.contains("robotd"), "{}", error.message);
    }

    #[test]
    fn model_api_is_reported() {
        let s = state();
        let response = dispatch(
            &s,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::RobotModelApi,
        );
        let result: proto::ModelApiResult = response.result_as().unwrap();
        assert_eq!(result.model_api, MODEL_API);
    }

    #[test]
    fn durations_accept_seconds_and_millis() {
        assert_eq!(parse_duration("2s").unwrap(), Duration::from_secs(2));
        assert_eq!(parse_duration("500ms").unwrap(), Duration::from_millis(500));
        assert_eq!(parse_duration("3").unwrap(), Duration::from_secs(3));
        assert!(parse_duration("soon").is_err());
    }

    /// **The spasm.** One dropped bus read is ordinary — `robotd` logs it as such — and it
    /// must be invisible. It was not: the tick lost its sample, so the policy stopped, the
    /// loop commanded `hold`, and `hold` was the home pose left over from bring-up. On a
    /// board with a monitor attached that happened ~8 times a minute, each one a jerk toward
    /// standing mid-stride, followed by a controller reset on the way back.
    ///
    /// Three assertions, one per link in that chain.
    #[test]
    fn a_dropped_read_is_survived_rather_than_jerked_through() {
        let mut walking = duck_control::Sensors::default();
        walking.positions[2] = 0.9; // mid-stride, nowhere near the home pose
        let mut coast = Coast::new();

        // A fresh sample is what it says it is, and it is remembered.
        assert_eq!(coast.sample(Some(walking)), Some(walking));
        assert_eq!(coast.known_positions(DEFAULT_POSITION), walking.positions);

        // 1. A drop keeps the policy driving on the last sample rather than dropping it.
        for tick in 1..=COAST_TICKS {
            assert_eq!(
                coast.sample(None),
                Some(walking),
                "drop {tick} must coast, not go blind"
            );
        }

        // 2. Past the coast the robot really is blind, and says so.
        assert_eq!(
            coast.sample(None),
            None,
            "a bus that stays down must stop the policy"
        );

        // 3. And even then the fallback holds where the robot *was*, never the home pose:
        // this is the assertion whose absence was the bug.
        assert_eq!(
            coast.known_positions(DEFAULT_POSITION),
            walking.positions,
            "a blind tick must hold the last known pose, not snap to home"
        );
        assert_ne!(coast.known_positions(DEFAULT_POSITION), DEFAULT_POSITION);

        // A sample arriving clears the coast, so the next drop gets the full allowance.
        assert_eq!(coast.sample(Some(walking)), Some(walking));
        assert_eq!(coast.sample(None), Some(walking));
    }

    #[test]
    fn walk_imu_gap_keeps_the_active_balance_handoff_and_resumes_at_zero_speed() {
        use duck_control::Sensors;
        let intents = Intents::new();
        intents.set_enabled(true);
        let mut balance_drive = true;
        let mut driving = true;
        let mut ema = [0.1; 3];
        let upright = Sensors::default();
        let start = Instant::now();
        let mut feedback = WalkFeedback::Tracking(start);
        // No HOME authorization after active-balance handoff. Include a second independent gap.
        for (tick, ready) in [false, true, true, false, false, true]
            .into_iter()
            .enumerate()
        {
            let now = start + Duration::from_millis((tick as u64 + 1) * 20);
            intents.set_twist([0.2; 3]);
            let mut snapshot = intents.snapshot();
            let step = feedback.check(now, snapshot.enabled, ready, Some(&upright), false, -0.9);
            balance_drive &= step.preserves_drive(driving);
            gate_walk_feedback(step, &intents, &mut snapshot, &mut ema);
            assert!(snapshot.enabled && Bringup::Ready.ready_to_drive(false, balance_drive));
            if step != FeedbackStep::Normal {
                assert_eq!(snapshot.command.twist, [0.0; 3]);
                assert_eq!(intents.snapshot().command.twist, [0.0; 3]);
                assert_eq!(ema, [0.0; 3]);
            }
            driving = step != FeedbackStep::Hold;
            assert_eq!(driving, ready);
            if driving {
                feedback = WalkFeedback::Tracking(now);
            }
        }
    }

    #[test]
    fn park_relax_or_maintenance_during_imu_hold_cannot_resume_the_walk() {
        use duck_control::Sensors;
        for op in ["park", "relax", "maintenance", "disable"] {
            let intents = Intents::new();
            intents.set_enabled(true);
            let mut feedback = WalkFeedback::Tracking(Instant::now());
            assert_eq!(
                feedback.check(Instant::now(), true, false, None, false, -0.9),
                FeedbackStep::Hold
            );
            match op {
                "park" => assert!(intents.request_park()),
                "relax" => intents.request_relax(),
                "disable" => intents.set_enabled(false),
                _ => {}
            }
            let step = feedback.check(
                Instant::now(),
                intents.enabled() && op != "maintenance",
                true,
                Some(&Sensors::default()),
                false,
                -0.9,
            );
            assert!(!step.preserves_drive(false), "{op}");
            assert!(matches!(feedback, WalkFeedback::Inactive));
        }
        let intents = Intents::new();
        intents.set_enabled(true);
        let mut snapshot = intents.snapshot();
        let mut ema = [0.1; 3];
        gate_walk_feedback(
            FeedbackStep::Stop("walk IMU feedback timed out"),
            &intents,
            &mut snapshot,
            &mut ema,
        );
        assert!(!snapshot.enabled && !intents.enabled());
    }

    /// The other half of the same jerk: coming back from a one-tick interruption must not
    /// reset the controller, because that zeroes the action the policy observes and drops the
    /// low-pass anchor — the discontinuity the reset is meant to avoid.
    #[test]
    fn a_hiccup_does_not_reset_the_controller_but_a_pause_does() {
        let now = Instant::now();

        assert!(
            !reset_on_resume(Some(now - Duration::from_millis(20)), now),
            "one tick of a bad bus is not a pause"
        );
        assert!(
            !reset_on_resume(Some(now - (RESET_AFTER_PAUSE / 2)), now),
            "nor is anything inside the window"
        );
        assert!(
            reset_on_resume(Some(now - RESET_AFTER_PAUSE), now),
            "a real pause resets"
        );
        assert!(
            reset_on_resume(None, now),
            "the first time the policy ever drives is a reset"
        );
    }

    /// **The startup invariant.** The loop must command the pose it *found*, not the home
    /// pose and nothing interpolated — an update restarting `robotd` while the robot stands
    /// must not move it.
    ///
    /// `frozen()` so the fake robot does not follow commands: if the loop were re-reading
    /// and re-adopting each tick, a tracking fake would hide the bug.
    #[tokio::test]
    async fn the_loop_holds_the_pose_it_started_in() {
        let mut resting = DEFAULT_POSITION;
        resting[0] = 0.42; // deliberately not the home pose
        let io = FakeIo::at(resting).frozen();

        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe(&mut io, loop_state, Duration::from_millis(2)).await;
            tx.send(io.last_written).unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let written = rx.recv().unwrap().expect("the loop must command something");
        assert_eq!(
            written.positions, resting,
            "the loop moved the robot instead of holding where it found it"
        );
    }

    /// **The policy-failure contract.** A policy that cannot load must not stop the robot
    /// working: the loop keeps ticking at rate, holds its pose, and health says why.
    ///
    /// This is the branch that makes a broken bundle a rollback instead of an outage. It
    /// nearly did not work at all — `ort` does not return an error when ONNX Runtime is
    /// missing, it `expect`s deep inside a lazy init, so the control thread died, no tick
    /// ever landed, and health reported "the loop has not completed a cycle" forever. The
    /// daemon looked wedged rather than saying what was wrong.
    ///
    /// Works whether or not ONNX Runtime is installed: with it, the bogus path fails to
    /// load; without it, the runtime probe fails first. Either way the contract is the same.
    #[tokio::test]
    async fn an_unloadable_policy_holds_the_pose_and_reports_why() {
        let mut params = fake_params();
        params.policy.walk = Some(PathBuf::from("/nonexistent/definitely-not-a-policy.onnx"));
        params.policy.stand = None;

        let resting = DEFAULT_POSITION;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        // Enabled, so this is not passing merely because nothing asked the robot to move.
        intents.set_enabled(true);
        intents.set_twist([0.4, 0.0, 0.0]);

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            FakeIo::at(resting).frozen(),
            loop_state,
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));

        let deadline = Instant::now() + Duration::from_secs(5);
        while s.ticks.load(Ordering::Relaxed) < 5 && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let ticks = s.ticks.load(Ordering::Relaxed);
        let health = s.health();
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert!(
            ticks >= 5,
            "the loop must keep running without a policy, got {ticks} ticks"
        );
        assert!(!health.healthy, "a robot that cannot walk is not healthy");
        let reason = health.reason.unwrap_or_default();
        assert!(
            reason.contains("policy"),
            "health must name the policy as the cause, got {reason:?}"
        );
        // The detail, not just the category. The updater quotes this string as the reason it
        // rolled a release back, so "policy unavailable" on its own is not actionable — that
        // is the same failure as the useless "loop has not completed a cycle" this branch
        // exists to avoid. Which detail arrives depends on the machine: the bogus path where
        // ONNX Runtime is installed, the runtime's own diagnosis where it is not.
        assert!(
            reason.contains("definitely-not-a-policy.onnx") || reason.contains("ONNX Runtime"),
            "health must carry the underlying cause, got {reason:?}"
        );
        assert!(
            !s.moving.load(Ordering::Relaxed),
            "nothing should be reported as moving"
        );
    }

    /// **The reporting claim.** Safety says it reports what it refused rather than silently
    /// altering commands — that is only true if the reason reaches the state stream.
    ///
    /// The deadman is the easiest limit to provoke: intents start maximally stale, so a
    /// loop with the policy enabled and nothing driving it must publish a frame whose twist
    /// was zeroed and whose `limited_by` says why. Without this, a client watching the robot
    /// ignore its command has no way to tell a limit from a bug.
    #[tokio::test]
    async fn the_state_stream_reports_why_a_command_was_refused() {
        let params = Params {
            policy: params::PolicyParams {
                enabled: false,
                ..params::PolicyParams::default()
            },
            ..fake_params()
        };
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let mut states = s.state_tx.subscribe();

        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);
        // Asked for, but never refreshed — so already past the deadman.
        intents.set_twist([0.4, 0.0, 0.0]);
        tokio::time::sleep(Duration::from_millis(params.safety.deadman_ms + 20)).await;

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            FakeIo::at(DEFAULT_POSITION),
            loop_state,
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));

        let frame = tokio::time::timeout(Duration::from_secs(5), states.recv())
            .await
            .expect("a frame within five seconds")
            .expect("the stream stayed open");

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert_eq!(
            frame.movement.requested,
            [0.4, 0.0, 0.0],
            "what the client asked for must survive to the stream"
        );
        assert_eq!(
            frame.movement.applied, [0.0; 3],
            "a stale twist must be zeroed"
        );
        assert!(
            frame.movement.limited_by.contains(&"deadman".to_owned()),
            "the reason must be named, got {:?}",
            frame.movement.limited_by
        );
        assert_eq!(frame.policy, "held", "no policy was loaded");
        assert_eq!(frame.joints.len(), NUM_JOINTS);
    }

    /// Assembling a frame allocates, on the thread that should not be visiting the
    /// allocator without reason. With nobody subscribed — the normal case on a robot —
    /// nothing should be built at all.
    #[tokio::test]
    async fn no_subscribers_means_no_frames() {
        let params = Params {
            policy: params::PolicyParams {
                enabled: false,
                ..params::PolicyParams::default()
            },
            ..fake_params()
        };
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        assert_eq!(s.state_tx.receiver_count(), 0);

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            FakeIo::at(DEFAULT_POSITION),
            loop_state,
            Arc::new(Intents::new()),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));
        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        // Subscribing afterwards must find an empty channel: nothing was published while
        // no one was listening.
        let mut late = s.state_tx.subscribe();
        assert!(
            late.try_recv().is_err(),
            "frames were built with nobody subscribed"
        );
    }

    /// **The regression.** A board powered on before its servos gets no answer from the bus.
    /// That used to kill the control thread outright — `robotd` stayed up, kept serving the
    /// socket, and never ticked again no matter what happened to the robot afterwards. Only
    /// `systemctl restart robotd` recovered it, and nothing said so.
    ///
    /// So: fail the first few reads, then answer, and require the loop to be running.
    #[tokio::test(start_paused = true)]
    async fn the_loop_waits_for_the_bus_rather_than_giving_up() {
        let mut resting = DEFAULT_POSITION;
        resting[0] = 0.42;
        // Three failures is arbitrary; one is enough to have broken the old code.
        let io = FakeIo::at(resting).failing_reads(3).frozen();

        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe(&mut io, loop_state, Duration::from_millis(2)).await;
            tx.send(io.last_written).unwrap();
        });

        // Bounded, so a regression fails the test instead of hanging CI forever.
        for _ in 0..10_000 {
            if s.ticks.load(Ordering::Relaxed) >= 3 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(
            s.ticks.load(Ordering::Relaxed) >= 3,
            "the loop never started ticking; it gave up on the bus instead of waiting"
        );

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        // And it still adopted the pose it found rather than the home pose — waiting must
        // not cost the startup invariant.
        let written = rx.recv().unwrap().expect("the loop must command something");
        assert_eq!(written.positions, resting);
    }

    /// **The invariant the battery field lives or dies by.** A flat pack must be reported and
    /// must not touch the verdict.
    ///
    /// If it ever did, updating a robot on a low battery would roll the release back — and the
    /// replacement would be judged on the same low battery, so the robot could not be updated
    /// at all until someone noticed and charged it. The whole reason `degraded` exists is to
    /// keep board conditions out of the rollback decision; a battery that gated would walk
    /// straight back into it.
    #[test]
    fn a_flat_battery_is_reported_and_changes_no_verdict() {
        let s = state();
        ticked(&s, 100);
        // Below BATTERY_EMPTY_V: the pack is done and the robot is struggling.
        s.battery_v.store(6.1f64.to_bits(), Ordering::Relaxed);

        let health = s.health();
        let battery = health.battery.expect("a flat battery is still a reading");
        assert!(battery.volts < duck_control::BATTERY_EMPTY_V);
        assert_eq!(battery.percent, 0.0);

        assert!(health.healthy, "{:?}", health.reason);
        assert!(!health.degraded);
    }

    /// Zero volts is what the atomic holds before the first read lands, and it must reach the
    /// wire as absent rather than as a pack at 0 V — otherwise `robotctl health` announces a
    /// flat battery on every robot that has been up for less than a second.
    #[test]
    fn an_unread_battery_is_absent_not_empty() {
        let s = state();
        ticked(&s, 1);
        assert_eq!(s.battery_v.load(Ordering::Relaxed), 0);
        assert!(s.health().battery.is_none());
    }

    /// The reading travels on every answer, not only the healthy one — a robot that is
    /// unhealthy *because* it is out of power is exactly when someone wants to see the pack.
    #[test]
    fn battery_is_reported_alongside_an_unhealthy_verdict() {
        let s = state();
        s.startup_bus_failures.store(4, Ordering::Relaxed);
        s.battery_v.store(7.5f64.to_bits(), Ordering::Relaxed);
        s.motor_max_c.store(48.0f64.to_bits(), Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        assert!(
            health.battery.is_some(),
            "battery dropped from a bad answer"
        );
        // The rest of the description too: an unhealthy robot is exactly when someone needs
        // the whole picture, not a verdict on its own.
        assert!(health.motors.is_some(), "thermals dropped");
        assert!(health.control_loop.is_some(), "loop section dropped");
        assert!(health.imu.is_some(), "imu section dropped");
        // And the number *this* verdict was based on: "no robot on the motor bus" is only
        // actionable next to the count of attempts behind it.
        assert_eq!(health.bus.startup_failures, 4);
    }

    /// The loop section must carry the numbers the verdict was decided from, so a reader can
    /// check it rather than take it on faith.
    ///
    /// That distinction has already paid once: 43.9 Hz with `missed = 0` is a loop being
    /// *woken* late, not a loop doing too much, and the two have entirely different fixes.
    #[test]
    fn the_loop_section_reports_what_the_verdict_used() {
        let s = state();
        ticked(&s, 2490);
        s.achieved_hz.store(49.8f64.to_bits(), Ordering::Relaxed);
        s.missed.store(3, Ordering::Relaxed);

        let l = s.health().control_loop.expect("loop section");
        assert_eq!(l.achieved_hz, Some(49.8));
        assert_eq!(l.target_hz, 50.0);
        assert_eq!(l.ticks, 2490);
        assert_eq!(l.missed, 3);

        // Unmeasured stays unmeasured rather than becoming 0 Hz — that would describe a
        // stopped loop, which is the opposite of "started less than a second ago".
        s.achieved_hz.store(0, Ordering::Relaxed);
        assert_eq!(s.health().control_loop.unwrap().achieved_hz, None);
    }

    /// The hottest joint is named, not merely measured. "48 °C" prompts "which one?", and the
    /// answer decides whether it is the knee holding the robot up or something wrong.
    #[test]
    fn thermals_name_the_hottest_joint() {
        let s = state();
        ticked(&s, 100);
        let knee = duck_control::JOINT_NAMES
            .iter()
            .position(|n| *n == "left_knee")
            .unwrap();
        s.motor_max_c.store(48.0f64.to_bits(), Ordering::Relaxed);
        s.motor_mean_c.store(36.0f64.to_bits(), Ordering::Relaxed);
        s.motor_hottest.store(knee as u32, Ordering::Relaxed);

        let motors = s.health().motors.expect("thermals");
        assert_eq!(motors.hottest, "left_knee");
        assert_eq!(motors.max_c, 48.0);
        assert_eq!(motors.mean_c, 36.0);

        // A servo cooking must not change the verdict, for the same reason a flat pack must
        // not: it is a fact about the robot, not evidence about the release.
        assert!(s.health().healthy);
    }

    /// Unread thermals are absent, not 0 °C — which would read as a robot in a freezer.
    #[test]
    fn unread_thermals_are_absent() {
        let s = state();
        ticked(&s, 1);
        assert!(s.health().motors.is_none());
        assert!(s.health().cpu_temp_c.is_none());
    }

    /// Board and servo temperatures are separate readings, and the case that justifies both is
    /// them disagreeing: a board cooking behind a blocked vent while the motors sit idle and
    /// cool. One number could not express it.
    #[test]
    fn a_hot_board_and_cool_motors_are_both_reported() {
        let s = state();
        ticked(&s, 100);
        s.cpu_temp_c.store(84.0f64.to_bits(), Ordering::Relaxed);
        s.motor_max_c.store(31.0f64.to_bits(), Ordering::Relaxed);
        s.motor_mean_c.store(30.0f64.to_bits(), Ordering::Relaxed);

        let health = s.health();
        assert_eq!(health.cpu_temp_c, Some(84.0));
        assert_eq!(health.motors.expect("thermals").max_c, 31.0);
        // And neither touches the verdict — a warm afternoon is not a bad release.
        assert!(health.healthy);
    }

    /// While waiting, health must say *why*. The update system quotes this string as the
    /// reason it rolled a release back, and "control loop has not completed a cycle yet"
    /// describes a robot that is about to start, not one that cannot see its servos.
    #[test]
    fn health_names_the_bus_while_waiting_for_it() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.startup_bus_failures.store(4, Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        let reason = health.reason.unwrap();
        assert!(
            reason.contains("motor bus") && reason.contains("servo power"),
            "unactionable reason: {reason}"
        );
    }

    /// **The regression.** A bus that cannot be *opened* — or whose register check fails,
    /// which is what an unpowered board does — used to fall off the end of the control
    /// thread. No loop was created and nothing had been recorded, so health fell back to
    /// "control loop has not completed a cycle yet" for the life of the process: the one
    /// message that says nothing about the cause. Retrying the first *read* did not help,
    /// because execution never reached it.
    #[tokio::test(start_paused = true)]
    async fn a_bus_that_cannot_be_opened_is_reported_rather_than_abandoned() {
        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let waiter_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            open_bus_waiting(
                "/dev/definitely-not-a-bus",
                &BusProtocol::default(),
                false,
                &waiter_state,
            )
            .await
            .is_none()
        });

        // Bounded, so a regression fails rather than hanging CI.
        for _ in 0..10_000 {
            if s.startup_bus_failures.load(Ordering::Relaxed) > 0 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(
            s.startup_bus_failures.load(Ordering::Relaxed) > 0,
            "an unopenable bus must be recorded, or health cannot explain the silence"
        );
        // Which is exactly what health needs to name it and to pass the update gate.
        assert!(s.health().degraded);

        s.shutdown.store(true, Ordering::Relaxed);
        assert!(handle.await.unwrap(), "must give up only on shutdown");
    }

    /// A silent bus must be *degraded*, not unhealthy: it reports the same before and after
    /// a swap, so rolling a release back cannot fix it and only wastes an update. An
    /// unpowered bench board is the case that has to keep updating.
    #[test]
    fn a_silent_bus_is_degraded_rather_than_unhealthy() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.startup_bus_failures.store(4, Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        assert!(
            health.degraded,
            "an unpowered board would roll back releases"
        );
    }

    // ── the policy channel ───────────────────────────────────────────────
    //
    // `docs/design/policy-channel-design.md`. These are the rules that keep `policy load` from
    // being a way to break a robot: what is refused before anything is queued, and what a
    // failure costs.

    fn shape_error(path: &str) -> PolicyError {
        PolicyError::Shape {
            path: PathBuf::from(path),
            what: "observation width",
            expected: "61".into(),
            got: "51".into(),
        }
    }

    /// **A board with no ONNX Runtime must keep its overrides.**
    ///
    /// The failure this prevents is quiet and total: without the check, a missing dylib fails
    /// every path in turn, each failure reads as "that slot's file is bad", and a robot silently
    /// loses its whole policy configuration because a library was not installed. The daemon then
    /// runs release defaults it was told not to, while the config file still says otherwise.
    #[test]
    fn a_fault_that_names_no_file_drops_nothing() {
        let mut policy = params::PolicyParams::default();
        policy.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        policy.set_slot(Slot::Roulade, Some(PathBuf::from("/srv/roll.onnx")));
        let mut errors = SlotErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |_| {
            Err(PolicyError::RuntimeMissing {
                searched: "libonnxruntime.so".into(),
                detail: "cannot open shared object file".into(),
            })
        });

        assert_eq!(
            policy.slot(Slot::Walk).as_deref(),
            Some(std::path::Path::new("/srv/mine.onnx")),
            "a missing runtime is not evidence against anybody's file"
        );
        assert!(policy.slot(Slot::Roulade).is_some());
        assert!(errors.get(Slot::Walk).is_none(), "and nothing to report");
    }

    /// An override that will not load costs its slot, and the slot falls back to the default
    /// rather than emptying — a robot that loses `walk` cannot walk at all.
    #[test]
    fn an_unloadable_override_falls_back_to_the_default() {
        let mut policy = params::PolicyParams::default();
        policy.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let mut errors = SlotErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |path| {
            Err(shape_error(&path.display().to_string()))
        });

        assert!(policy.slot(Slot::Walk).is_none(), "the override is dropped");
        assert_eq!(
            policy.resolved().walk,
            PathBuf::from(params::POLICY_DIR).join("velstand.onnx"),
            "and the slot resolves to this robot's own policy"
        );
        let reason = errors.get(Slot::Walk).expect("the reason is kept");
        assert!(reason.contains("51"), "and it names the shape: {reason}");
    }

    /// **Only overrides are dropped.** An official path that will not load is a broken release,
    /// and it has to reach the health gate as unhealthy — that is what rolls it back. Quietly
    /// falling back would leave a duck standing still and a release that passed.
    #[test]
    fn an_official_path_is_never_validated_away() {
        let mut policy = params::PolicyParams::default();
        policy.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let asked = std::cell::RefCell::new(Vec::new());
        let mut errors = SlotErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |path| {
            asked.borrow_mut().push(path.display().to_string());
            Ok(())
        });

        assert_eq!(
            asked.into_inner(),
            vec!["/srv/mine.onnx".to_string()],
            "the six slots resolving to release defaults are not this check's business"
        );
    }

    /// **The health-gate rule.** A slot running its default because somebody's override went
    /// missing is degraded, never unhealthy.
    ///
    /// Get this wrong and a stale config line rolls back every daemon release that follows it:
    /// the robot is unhealthy at boot, the gate reverts, the next release fails the same way, and
    /// nothing in the update could ever have supplied the file. Degraded passes the gate and
    /// still says what is wrong.
    #[test]
    fn a_slot_that_fell_back_is_degraded_and_not_unhealthy() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.ticks.store(1, Ordering::Relaxed);
        s.last_tick_us
            .store(s.started.elapsed().as_micros() as u64, Ordering::Relaxed);

        let mut slots = s.policy_slots.load().as_ref().clone();
        slots[0].error = Some("/srv/mine.onnx: observation width is 51, expected 61".into());
        s.policy_slots.store(Arc::new(slots));

        let health = s.health();
        assert!(!health.healthy);
        assert!(health.degraded, "this must not roll a release back");
        let reason = health.reason.unwrap();
        assert!(reason.contains("walk"), "it names the slot: {reason}");
        assert!(reason.contains("51"), "and the reason: {reason}");
    }

    /// A slot name this build does not have must come back as a refusal listing the ones it does.
    /// `ground_pick` against `groundPick` is the mistake worth costing one line rather than a
    /// debugging session.
    #[test]
    fn an_unknown_slot_is_refused_with_the_names() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("groundPick".into()),
                path: Some("/srv/x.onnx".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        let reason = result.reason.unwrap();
        assert!(reason.contains("ground_pick"), "{reason}");
        assert!(intents.take_policy_change().is_none(), "nothing was queued");
    }

    /// **`robot.loadPolicy` writes the file.** A slot is a config key and nothing else, so a
    /// swap nothing records is one the next restart undoes — which made the method and
    /// `robotctl policy load` the same words with different durability depending on who asked.
    ///
    /// A reset is the half testable without a runtime: it takes the same path and skips only the
    /// shape gate. It also covers the case worth being sure about, where the loop has nothing to
    /// do and the *file* does — a hand-edited override nobody restarted into is reconciled here,
    /// and the caller is told, because it is the only visible sign that the next boot changed.
    #[test]
    fn a_reset_clears_the_config_key_even_when_the_loop_has_nothing_to_do() {
        let dir = tempfile::tempdir().expect("tempdir");
        let config = dir.path().join("robotd.toml");
        std::fs::write(&config, "[policy]\nwalk = \"/srv/never-loaded.onnx\"\n").expect("write");

        let s = RobotState::new(&Params::default(), &config, false, false);
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        let written = std::fs::read_to_string(&config).expect("read");
        assert!(!written.contains("never-loaded"), "{written}");
        let reason = result.reason.expect("the loop had nothing to do");
        assert!(
            reason.contains("robotd.toml"),
            "it says the file moved: {reason}"
        );
    }

    /// `robotd`'s working directory is not the caller's, so a relative path names a different
    /// file at each end. Refused rather than resolved against whatever the daemon happens to be
    /// sitting in.
    #[test]
    fn a_relative_policy_path_is_refused() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: Some("mine.onnx".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(result.reason.unwrap().contains("absolute"));
        assert!(intents.take_policy_change().is_none());
    }

    /// The one combination the wire type can express and nothing means. Refused with the thing
    /// the caller probably meant, because "omit both" is not guessable from a rejection.
    #[test]
    fn a_path_without_a_slot_is_refused() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: None,
                path: Some("/srv/x.onnx".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(result.reason.unwrap().contains("omit both"));
    }

    /// The sentinel that switches a slot off has to reach the loop: it names no file, so the
    /// absolute-path rule and the shape check both have to stand aside for it. This is what
    /// `RemiFabre/microduck-flamingo-cycle` needs — it does its own two-foot stand, so the
    /// standing network must not be selectable by command magnitude.
    #[test]
    fn a_slot_can_be_switched_off_by_name() {
        // A real file, because an accepted load is recorded in one before it is queued.
        let dir = tempfile::tempdir().expect("tempdir");
        let config = dir.path().join("robotd.toml");
        std::fs::write(&config, "[policy]\n").expect("write");

        let s = RobotState::new(&Params::default(), &config, false, false);
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("stand".into()),
                path: Some("none".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted, "{:?}", result.reason);
        assert_eq!(
            intents.take_policy_change(),
            Some(intents::PolicyChange::Slot {
                slot: Slot::Stand,
                path: Some(PathBuf::from("none"))
            })
        );
        let written = std::fs::read_to_string(&config).expect("read");
        assert!(
            written.contains("stand = \"none\""),
            "the sentinel is recorded, or the next boot undoes it: {written}"
        );
    }

    /// **The walking slot cannot be switched off**, and asking must be refused rather than
    /// accepted-then-ignored.
    ///
    /// It was accepted, and `resolved` panicked on the result — in the control thread, so the
    /// robot stopped ticking while the daemon carried on answering its socket, and the config it
    /// had already written panicked the same way at every restart after.
    #[test]
    fn the_walking_slot_cannot_be_switched_off() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: Some("none".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        let reason = result.reason.unwrap();
        assert!(
            reason.contains("policy reset walk"),
            "with the way out: {reason}"
        );
        assert!(intents.take_policy_change().is_none(), "and nothing queued");
    }

    /// A board that already has `walk = "none"` — written before it was refused — must come up
    /// walking and say why, not carry the fault forever. Degraded, like every other override this
    /// board cannot honour: the release is fine, and rolling one back would fix nothing.
    #[test]
    fn a_config_that_disables_walking_is_repaired_at_startup() {
        let mut policy = params::PolicyParams::default();
        policy.set_slot(Slot::Walk, Some(PathBuf::from("none")));
        let mut errors = SlotErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |_| Ok(()));

        assert!(policy.slot(Slot::Walk).is_none(), "the line is dropped");
        assert!(
            policy.resolved().walk.starts_with(params::POLICY_DIR),
            "and the robot walks"
        );
        assert!(
            errors
                .get(Slot::Walk)
                .unwrap()
                .contains("cannot be switched off"),
            "and health says so"
        );
    }

    /// But "switch off" needs a slot to switch off. Without one it is indistinguishable from
    /// asking to reset everything, and guessing between those two is not on.
    #[test]
    fn switching_off_with_no_slot_is_refused() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: None,
                path: Some("none".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(intents.take_policy_change().is_none());
    }

    /// Writing an override a disabled loop will never read is a config edit that silently does
    /// nothing — the exact failure `robotctl policy load` exists to remove.
    #[test]
    fn loading_is_refused_while_policies_are_disabled() {
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(result.reason.unwrap().contains("disabled"));
    }

    /// **Resetting a slot nobody overrode is an acceptance with nothing behind it.**
    ///
    /// The report from a board: `policy reset` on an untouched robot still sent it home, reloaded
    /// seven networks and came back to exactly what it was running. The caller asked for a state
    /// and already had it, which is what `robot.setMode` has always called an acceptance.
    #[test]
    fn resetting_an_untouched_slot_queues_nothing() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(
            result.accepted,
            "asking for the state you have is not an error"
        );
        let reason = result
            .reason
            .expect("an acceptance that did nothing says so");
        assert!(reason.contains("already"), "{reason}");
        assert!(
            intents.take_policy_change().is_none(),
            "and the loop is never told to go home"
        );
    }

    /// The same for the whole-robot reset, which is the one somebody types when they are not sure
    /// what they changed — and therefore the one most often already true.
    #[test]
    fn resetting_everything_on_an_untouched_robot_queues_nothing() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: None,
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        assert!(result.reason.is_some(), "nothing to do, and it says so");
        assert!(intents.take_policy_change().is_none());
    }

    /// One overridden slot is enough to make a whole-robot reset real work. The short-circuit is
    /// an optimisation, and an optimisation that skipped a reset somebody needed would be a bug
    /// that hides the file they are trying to get rid of.
    #[test]
    fn one_override_makes_a_whole_reset_real_work() {
        let mut params = Params::default();
        params
            .policy
            .set_slot(Slot::KickLeft, Some(PathBuf::from("/srv/mine.onnx")));
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: None,
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        assert!(
            result.reason.is_none(),
            "there is work to do: {:?}",
            result.reason
        );
        // Also the proof that the naming-neither-slot-nor-file shape reaches the loop at all,
        // rather than being caught by one of the refusals above it.
        assert_eq!(
            intents.take_policy_change(),
            Some(intents::PolicyChange::ResetAll)
        );
    }

    /// **A slot that fell back is never "already done".**
    ///
    /// An override that failed at boot was dropped in memory, so the slot reads as
    /// not-overridden and running the default — indistinguishable from a slot nobody touched.
    /// Short-circuiting there would make `policy reset` refuse to clear the one thing it is most
    /// needed for: the error, and the config line still causing it at every boot.
    #[test]
    fn a_slot_that_fell_back_is_never_already_done() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let mut slots = s.policy_slots.load().as_ref().clone();
        slots[0].error = Some("/srv/gone.onnx: No such file".into());
        s.policy_slots.store(Arc::new(slots));

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        assert!(
            result.reason.is_none(),
            "clearing the error is the work: {:?}",
            result.reason
        );
        assert!(intents.take_policy_change().is_some());
    }

    /// **The index a client's skill name resolves to must be the index the loop runs.**
    ///
    /// Three lists are derived from the resolved skills — the names `robot.policies` publishes,
    /// the paths handed to `Policy`, and the definitions the controller reads for durations —
    /// and a client's request is routed by *position* in the first. If they ever disagreed in
    /// length or order, asking for one skill would run another, which is the kind of wrong that
    /// looks like a bad policy rather than a bad index.
    ///
    /// They agree because `resolved_skills` drops anything whose path does not resolve, so every
    /// surviving entry contributes exactly one element to each list. This pins that.
    #[test]
    fn every_derived_skill_list_is_the_same_length_and_order() {
        let mut params = Params::default();
        params.policy.skills = vec![
            params::SkillDef {
                name: "polite-bow".into(),
                path: Some(PathBuf::from("/srv/bow.onnx")),
                duration: 4.0,
                chain: false,
                ..Default::default()
            },
            // Switched off, so it must contribute to none of the three.
            params::SkillDef {
                name: "kick_right".into(),
                path: Some(PathBuf::from("none")),
                duration: 0.5,
                chain: false,
                ..Default::default()
            },
        ];
        let resolved = params.policy.resolved();

        let published = PolicyNames::of(&resolved).skills;
        let paths: Vec<_> = resolved
            .skills
            .iter()
            .filter_map(|s| s.resolved_path())
            .collect();

        assert_eq!(
            published,
            vec![
                "roulade".to_string(),
                "kick_left".to_string(),
                "polite-bow".to_string()
            ],
            "kick_right is switched off and roulade keeps its place"
        );
        assert_eq!(paths.len(), published.len(), "one path per published name");
        assert_eq!(
            resolved.skills.len(),
            published.len(),
            "and one definition per path"
        );
    }

    /// **A skill asked for while the policy is not driving is refused, not accepted.**
    ///
    /// The loop consumes a skill request only after the driving policy is ready.
    /// That is the same silence that made a policy load look broken earlier, and it is worth a
    /// sentence rather than a log line nobody is tailing.
    ///
    /// The message names the pad and nothing else, because nothing else can start the policy:
    /// `robotctl robot` has `init` and `relax` and no `enable`.
    #[test]
    fn a_skill_before_start_is_refused_with_what_to_do() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "roulade".into(),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        let reason = result.reason.unwrap();
        assert!(reason.contains("Start"), "{reason}");
        assert_eq!(intents.take_skills().skills, 0, "and nothing was queued");
    }

    /// Enabled but still ramping home is its own answer — it resolves on its own in a second,
    /// which "press Start" would send somebody chasing the wrong thing.
    #[test]
    fn a_skill_mid_ramp_says_to_wait() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "roulade".into(),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(result.reason.unwrap().contains("wait for drive readiness"));
    }

    /// **A reload picks up a skill added since startup.**
    ///
    /// Adding one is a config write, and a robot only has the skills its loop resolved — so
    /// without re-reading the file, `policy add` meant `systemctl restart robotd`, which is a
    /// poor answer to "I want to try a gait".
    #[test]
    fn a_reload_re_reads_the_skills_from_disk() {
        let dir = tempfile::tempdir().unwrap();
        let config = dir.path().join("robotd.toml");
        std::fs::write(&config, "[policy]\n").unwrap();
        assert_eq!(
            params::Params::load(&config, false)
                .unwrap()
                .policy
                .resolved()
                .skills
                .len(),
            3,
            "the built-in three"
        );

        std::fs::write(
            &config,
            "[policy]\n[[policy.skill]]\nname = \"polite-bow\"\npath = \"/srv/bow.onnx\"\nduration = 4.0\n",
        )
        .unwrap();
        let names: Vec<String> = params::Params::load(&config, false)
            .unwrap()
            .policy
            .resolved()
            .skills
            .iter()
            .map(|s| s.name.clone())
            .collect();
        assert!(names.contains(&"polite-bow".to_string()), "{names:?}");
    }

    /// **A live mode switch survives a reload.** `robot.setMode` deliberately does not write
    /// config, so adopting the file's mode would undo a switch as a side effect of adding a
    /// skill — a duck on wheels quietly going back to legs because somebody tried a bow.
    #[test]
    fn a_reload_keeps_the_mode_the_robot_is_in() {
        let mut on_disk = params::PolicyParams::default();
        assert_eq!(on_disk.mode, Mode::Walk, "the file says walk");

        // What the loop does: take the file's `[policy]`, keep the mode it is running.
        let live = Mode::Roller;
        on_disk.mode = live;
        assert_eq!(on_disk.resolved().mode, Mode::Roller);
        assert!(
            on_disk.resolved().walk.ends_with("roller.onnx"),
            "and the roller's own networks with it"
        );
    }

    /// **A reload must not touch anybody's overrides.**
    ///
    /// `Reload` and `ResetAll` both name no slot and no path, and while the intent was a pair of
    /// `Option`s they were the same value — so installing a newer policy set, which ends in a
    /// reload, would have silently thrown away every `robotctl policy load` on the board. Three
    /// things to say needs three things to say them with.
    #[test]
    fn a_reload_is_not_a_reset() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotReloadPolicies,
        )
        .result_as()
        .unwrap();

        assert!(result.accepted, "{:?}", result.reason);
        assert_eq!(
            intents.take_policy_change(),
            Some(intents::PolicyChange::Reload),
            "a reload must be distinguishable from resetting every slot"
        );
    }

    /// And a reload is never short-circuited, because "already loaded" is exactly the answer it
    /// exists to disbelieve: installing a set swaps a symlink underneath unchanged paths, so
    /// every slot still resolves to the same string while the bytes behind it are new.
    #[test]
    fn a_reload_is_queued_even_when_nothing_looks_changed() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        // A robot with no overrides at all — the state `policy reset` would call already done.
        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotReloadPolicies,
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        assert!(result.reason.is_none(), "{:?}", result.reason);
        assert!(intents.take_policy_change().is_some());
    }

    /// A client waiting for an explicit home ramp can read its completion through robot.policies.
    #[test]
    fn robot_policies_publishes_home_and_seated_state() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let read = |s: &RobotState| -> proto::PoliciesResult {
            dispatch(
                s,
                &intents,
                proto::Id::Number(1),
                &proto::Call::RobotPolicies,
            )
            .result_as()
            .unwrap()
        };

        s.homed.store(false, Ordering::Relaxed);
        assert_eq!(
            read(&s).homed,
            Some(false),
            "a robot on its way home says so, rather than saying nothing"
        );

        s.homed.store(true, Ordering::Relaxed);
        assert_eq!(read(&s).homed, Some(true), "and says when it has arrived");

        // The seat, for the same reason and with the same shape: a client choosing between
        // `robot.init` and `robot.do sit_toggle` has no other way to know which one stands a duck
        // up, and guessing sits a standing one down every other press.
        assert_eq!(read(&s).sitting, Some(false), "a duck on its feet says so");
        s.sitting.store(true, Ordering::Relaxed);
        assert_eq!(
            read(&s).sitting,
            Some(true),
            "and a duck in its seat says so"
        );
    }

    /// `robot.policies` answers for every slot, including the empty ones, and says where each
    /// file came from. A client rendering a table needs the empty rows too — "this robot has no
    /// standing network" is an answer, not a gap.
    #[test]
    fn robot_policies_reports_every_slot_with_its_origin() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::PoliciesResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotPolicies,
        )
        .result_as()
        .unwrap();

        assert_eq!(result.mode, "walk");
        assert!(result.enabled);
        assert_eq!(result.slots.len(), Slot::ALL.len());
        for slot in &result.slots {
            // `stand` is the empty row by default — velstand stands on its own — and an
            // empty slot has no file to have come from anywhere.
            let expected = (slot.slot != "stand").then_some("official");
            assert_eq!(
                slot.origin.as_deref(),
                expected,
                "a default robot runs the release's own set: {slot:?}"
            );
            assert!(!slot.overridden, "{slot:?}");
            assert!(slot.error.is_none(), "{slot:?}");
        }
    }

    /// The three origins, told apart by the path — because the path is made of the answer.
    #[test]
    fn origin_comes_from_where_the_file_lives() {
        use std::path::Path;

        assert_eq!(
            origin_of(&Path::new(params::POLICY_DIR).join("alpha_walking.onnx")),
            "official",
            "the set the robot fetched from our own repo"
        );
        assert_eq!(
            origin_of(
                &Path::new(params::POLICY_LIBRARY)
                    .join("pollen-robotics/microduck-flamingo/main/policy.onnx")
            ),
            "official",
            "and one fetched singly from the same org"
        );
        assert_eq!(
            origin_of(
                &Path::new(params::POLICY_LIBRARY)
                    .join("RemiFabre/microduck-flamingo-cycle/main/policy.onnx")
            ),
            "community",
            "a stranger's, which is the whole point of the label"
        );
        assert_eq!(
            origin_of(Path::new("/home/pierre/my_walking.onnx")),
            "local",
            "and something somebody scp'd, which has no provenance at all"
        );
    }

    /// The library root itself, with no org under it, must not read as official — the org is the
    /// evidence, and a path with none of it is not a claim to anything.
    #[test]
    fn the_bare_library_root_is_not_official() {
        assert_eq!(
            origin_of(std::path::Path::new(params::POLICY_LIBRARY)),
            "local"
        );
    }

    /// An overridden slot must report as such, and a file outside the release is not `official`
    /// — the badge is what the whole origin split rests on, so it cannot be decoration.
    #[test]
    fn an_override_reports_as_local_and_overridden() {
        let mut params = Params::default();
        params
            .policy
            .set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::PoliciesResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotPolicies,
        )
        .result_as()
        .unwrap();

        let walk = result
            .slots
            .iter()
            .find(|s| s.slot == "walk")
            .expect("walk is always reported");
        assert_eq!(walk.origin.as_deref(), Some("local"));
        assert!(walk.overridden);
        assert_eq!(walk.path.as_deref(), Some("/srv/mine.onnx"));
    }

    /// The other unhealthy states *are* evidence about the release, so they must not be
    /// degraded — otherwise auto-rollback stops working for the cases it exists for.
    #[test]
    fn a_broken_control_loop_is_not_degraded() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.ticks.store(1, Ordering::Relaxed);
        s.consecutive_errors
            .store(s.max_consecutive_errors, Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        assert!(!health.degraded, "this must still roll back");
    }

    /// Before any read is attempted there is nothing to blame, so the plain starting-up
    /// message is still the honest one.
    #[test]
    fn health_says_merely_starting_before_the_first_read_fails() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let reason = s.health().reason.unwrap();
        assert!(reason.contains("not completed a cycle"), "{reason}");
    }

    /// A robot whose bus never answers must still shut down promptly. Waiting forever is
    /// correct; ignoring `systemctl stop` while doing it is not.
    #[tokio::test(start_paused = true)]
    async fn waiting_for_the_bus_still_honours_shutdown() {
        let io = FakeIo::at(DEFAULT_POSITION).failing_reads(u32::MAX);

        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe(&mut io, loop_state, Duration::from_millis(2)).await;
        });

        // Let it fail at least once, so shutdown lands mid-wait rather than before the start.
        for _ in 0..10_000 {
            if s.startup_bus_failures.load(Ordering::Relaxed) > 0 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(s.startup_bus_failures.load(Ordering::Relaxed) > 0);

        s.shutdown.store(true, Ordering::Relaxed);
        handle
            .await
            .expect("the loop must exit when asked, even with no bus");
        assert_eq!(
            s.ticks.load(Ordering::Relaxed),
            0,
            "nothing should have been commanded without a successful read"
        );
    }

    /// `control_loop` takes its IO by value, which makes the fake unreachable afterwards.
    /// This borrows instead so a test can inspect what was written.
    async fn control_loop_probe<T: RobotIo>(io: &mut T, state: Arc<RobotState>, period: Duration) {
        control_loop_probe_with(io, state, Arc::new(Intents::new()), period).await
    }

    /// As above, with the intents the caller wants to drive — for the tests that need to press
    /// Start.
    async fn control_loop_probe_with<T: RobotIo>(
        io: &mut T,
        state: Arc<RobotState>,
        intents: Arc<Intents>,
        period: Duration,
    ) {
        struct Borrowed<'a, T>(&'a mut T);
        impl<T: RobotIo> RobotIo for Borrowed<'_, T> {
            fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
                self.0.read()
            }
            fn write(&mut self, t: &duck_control::JointTargets) -> duck_control::io::Result<()> {
                self.0.write(t)
            }
            fn set_gain(&mut self, kp: u16) -> duck_control::io::Result<()> {
                self.0.set_gain(kp)
            }
            fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
                self.0.set_torque(on)
            }
            fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
                self.0.reboot(id)
            }
            fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
                self.0.slow_sensors()
            }
        }
        control_loop(
            Borrowed(io),
            state,
            intents,
            fake_params(),
            PathBuf::from("/nonexistent/robotd.toml"),
            period,
            noop_poweroff(),
        )
        .await
    }

    /// **A restart must not move the robot**, and that is the invariant the old "never touch torque"
    /// rule existed to protect. It is unchanged: the loop reads, publishes and holds, and asks for no
    /// torque at all until someone enables the policy.
    ///
    /// `torque: None` is the assertion — not `Some(false)`. Nothing wrote to those registers, so an
    /// update that restarts `robotd` mid-stand leaves the servos exactly as they were.
    #[tokio::test]
    async fn a_restart_asks_for_no_torque() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe(&mut io, loop_state, Duration::from_millis(2)).await;
            tx.send((io.torque, io.torque_writes)).unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (torque, writes) = rx.recv().unwrap();
        assert_eq!(torque, None, "the loop powered the joints on its own");
        assert_eq!(writes, 0, "torque was written {writes} times at startup");
        assert!(!s.homed.load(Ordering::Relaxed));
    }

    #[tokio::test]
    async fn trial_restart_and_init_never_enable_the_policy() {
        check_hd1910_init(params::PolicyProfile::Hd1910WalkV2).await;
    }

    #[tokio::test]
    async fn ground_recovery_rpc_holds_without_a_policy_and_owner_eof_revokes_standing() {
        let mut params = fake_params();
        params.policy.enabled = false;
        params.policy.profile = params::PolicyProfile::Hd1910WalkV2;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        let io = FakeIo::at(DEFAULT_POSITION);
        let task = tokio::spawn(control_loop(
            io,
            state.clone(),
            intents.clone(),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(20),
            noop_poweroff(),
        ));
        let response = |peer: &str, call: proto::Call| {
            dispatch_with_peer(&state, &intents, proto::Id::Number(1), &call, Some(peer))
        };
        let result = tokio::time::timeout(Duration::from_secs(4), async {
            while state.ticks.load(Ordering::Relaxed) < 3 {
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
            let status: proto::GroundRecoveryStatus = response("owner", proto::Call::RobotStandUp)
                .result_as()
                .unwrap();
            assert_eq!(status.phase, "assessing");
            for (on, toggle) in [(false, false), (true, true), (false, true)] {
                let refused: proto::IntentResult = response(
                    "owner",
                    proto::Call::RobotEnable(proto::EnableParams {
                        on,
                        toggle,
                        stand_request_id: Some(status.request_id),
                    }),
                )
                .result_as()
                .unwrap();
                assert!(!refused.accepted);
                assert_eq!(state.recovery.lock().unwrap().status().phase, "assessing");
            }
            assert!(response("other", proto::Call::RobotStandUp).error.is_some());
            assert!(
                response(
                    "owner",
                    proto::Call::RobotMove(proto::MoveParams {
                        vx: 0.2,
                        vy: 0.0,
                        vyaw: 0.0
                    })
                )
                .error
                .is_some()
            );
            assert!(!apply_notification_with_peer(
                &state,
                &intents,
                "owner",
                &proto::Call::RobotMove(proto::MoveParams {
                    vx: 0.2,
                    vy: 0.,
                    vyaw: 0.
                })
            ));
            loop {
                let health = state.health().execution.unwrap();
                let r = health.ground_recovery.unwrap();
                assert!(!health.policy_enabled);
                assert!(r.phase != "failed", "{:?}", r.reason);
                if r.phase == "standing" {
                    assert!(!r.walk_ready);
                    assert!(r.reason.unwrap().contains("walking policy"));
                    break;
                }
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
            let repeated: proto::GroundRecoveryStatus =
                response("owner", proto::Call::RobotStandUp)
                    .result_as()
                    .unwrap();
            assert_eq!(repeated.request_id, status.request_id);
            drop(ServoConnectionGuard {
                state: state.clone(),
                intents: intents.clone(),
                peer: "owner".into(),
            });
            assert_eq!(state.recovery.lock().unwrap().status().phase, "failed");
            assert_eq!(intents.snapshot().command.twist, [0.; 3]);
            assert!(!intents.enabled());
        })
        .await;
        state.shutdown.store(true, Ordering::Relaxed);
        task.await.unwrap();
        result.unwrap();
    }

    #[tokio::test]
    async fn trial_read_outages_do_not_abort_home_or_revoke_enable() {
        struct DroppedReads {
            inner: FakeIo,
            remaining: Arc<std::sync::atomic::AtomicUsize>,
        }
        impl RobotIo for DroppedReads {
            fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
                let remaining = self.remaining.load(Ordering::Relaxed);
                if remaining > 0 {
                    self.remaining.fetch_sub(1, Ordering::Relaxed);
                    return Err(duck_control::io::IoError::Bus("injected read loss".into()));
                }
                self.inner.read()
            }
            fn write(&mut self, t: &duck_control::JointTargets) -> duck_control::io::Result<()> {
                self.inner.write(t)
            }
            fn set_gain(&mut self, kp: u16) -> duck_control::io::Result<()> {
                self.inner.set_gain(kp)
            }
            fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
                self.inner.set_torque(on)
            }
            fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
                self.inner.reboot(id)
            }
            fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
                self.inner.slow_sensors()
            }
        }
        let mut params = fake_params();
        params.policy.enabled = false;
        params.policy.profile = params::PolicyProfile::Hd1910SkillsV1;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        let remaining = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let io = DroppedReads {
            inner: FakeIo::at(DEFAULT_POSITION),
            remaining: remaining.clone(),
        };
        let loop_state = state.clone();
        let loop_intents = intents.clone();
        let task = tokio::spawn(async move {
            control_loop(
                io,
                loop_state,
                loop_intents,
                params,
                PathBuf::from("/nonexistent/robotd.toml"),
                Duration::from_millis(5),
                noop_poweroff(),
            )
            .await;
        });
        let result = tokio::time::timeout(Duration::from_secs(6), async {
            while state.ticks.load(Ordering::Relaxed) < 3 {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            intents.request_init();
            tokio::time::sleep(Duration::from_millis(100)).await;
            // Longer than the coast allowance, but well inside the home timeout.
            remaining.store(10, Ordering::Relaxed);
            while !state.homed.load(Ordering::Relaxed) {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert!(state.health().execution.unwrap().fault.is_none());
            assert!(
                !intents.enabled(),
                "feedback recovery must not enable policy"
            );
            intents.set_enabled(true);
            remaining.store(10, Ordering::Relaxed);
            while remaining.load(Ordering::Relaxed) != 0 {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            tokio::time::sleep(Duration::from_millis(30)).await;
            assert!(
                intents.enabled(),
                "read outages must pause, not revoke intent"
            );
            assert!(state.health().execution.unwrap().fault.is_none());
            intents.set_enabled(false);
            tokio::time::sleep(Duration::from_millis(20)).await;
            assert!(!intents.enabled(), "recovery must respect explicit stop");
        })
        .await;
        state.shutdown.store(true, Ordering::Relaxed);
        task.await.unwrap();
        result.unwrap();
    }

    #[tokio::test]
    async fn skills_restart_and_init_never_enable_the_policy() {
        check_hd1910_init(params::PolicyProfile::Hd1910SkillsV1).await;
    }

    async fn check_hd1910_init(profile: params::PolicyProfile) {
        let mut params = fake_params();
        params.policy.enabled = false;
        params.policy.profile = profile;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);
        let loop_state = Arc::clone(&state);
        let loop_intents = Arc::clone(&intents);
        let task = tokio::spawn(async move {
            control_loop(
                FakeIo::at(DEFAULT_POSITION),
                loop_state,
                loop_intents,
                params,
                PathBuf::from("/nonexistent/robotd.toml"),
                Duration::from_millis(5),
                noop_poweroff(),
            )
            .await;
        });
        tokio::time::timeout(Duration::from_secs(5), async {
            while state.ticks.load(Ordering::Relaxed) < 3 {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert!(!intents.enabled());
            assert!(!state.homed.load(Ordering::Relaxed));
            intents.request_init();
            while !state.homed.load(Ordering::Relaxed) {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert!(!intents.enabled());
            let execution = state.health().execution.unwrap();
            assert_eq!(
                execution.profile,
                if profile == params::PolicyProfile::Hd1910SkillsV1 {
                    "hd1910-skills-v1"
                } else {
                    "hd1910-walk-v2"
                }
            );
            assert_eq!(execution.state, "holding");
            assert!(!execution.policy_enabled);
            // A maintenance lease may move joints; ending it must not reuse an old home.
            state.servo_session_active.store(true, Ordering::Release);
            let at = state.ticks.load(Ordering::Relaxed);
            while state.ticks.load(Ordering::Relaxed) < at + 3 {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert!(!state.homed.load(Ordering::Relaxed));
            state.servo_session_active.store(false, Ordering::Release);
            let at = state.ticks.load(Ordering::Relaxed);
            while state.ticks.load(Ordering::Relaxed) < at + 3 {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert!(!state.homed.load(Ordering::Relaxed));
            assert!(!intents.enabled());
        })
        .await
        .expect("trial loop must reach a confirmed home without enabling policy");
        state.shutdown.store(true, Ordering::Relaxed);
        task.await.unwrap();
    }

    #[tokio::test]
    async fn trial_failed_init_is_visible_and_only_verified_relax_clears_fault() {
        let mut params = fake_params();
        params.policy.enabled = false;
        params.policy.profile = params::PolicyProfile::Hd1910WalkV2;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        let loop_state = Arc::clone(&state);
        let loop_intents = Arc::clone(&intents);
        let task = tokio::spawn(async move {
            let mut io = FakeIo::at(DEFAULT_POSITION);
            io.fail_next_torque = true;
            control_loop(
                io,
                loop_state,
                loop_intents,
                params,
                PathBuf::from("/nonexistent/robotd.toml"),
                Duration::from_millis(5),
                noop_poweroff(),
            )
            .await;
        });
        tokio::time::timeout(Duration::from_secs(3), async {
            while state.ticks.load(Ordering::Relaxed) < 3 {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            intents.request_init();
            loop {
                if let Some(e) = state.health().execution
                    && let Some(fault) = e.fault
                {
                    assert_eq!(e.state, "fault");
                    assert!(fault.contains("injected torque failure"));
                    break;
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert!(!state.health().healthy);
            assert!(state.health().degraded);
            assert!(!state.homed.load(Ordering::Relaxed));
            assert!(!intents.enabled());
            assert!(!state.protocol_restart_relaxed.load(Ordering::Acquire));
            intents.request_relax();
            loop {
                if state.health().execution.is_some_and(|e| e.fault.is_none()) {
                    break;
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert_eq!(state.health().execution.unwrap().state, "limp");
            assert!(!intents.enabled());
            assert!(state.protocol_restart_relaxed.load(Ordering::Acquire));
        })
        .await
        .expect("fault must be published and cleared after successful relax");
        state.shutdown.store(true, Ordering::Relaxed);
        task.await.unwrap();
    }

    #[tokio::test]
    async fn trial_failed_relax_is_visible_and_successful_retry_clears_fault() {
        let mut params = fake_params();
        params.policy.enabled = false;
        params.policy.profile = params::PolicyProfile::Hd1910WalkV2;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        let loop_state = Arc::clone(&state);
        let loop_intents = Arc::clone(&intents);
        let task = tokio::spawn(async move {
            let mut io = FakeIo::at(DEFAULT_POSITION);
            io.fail_next_torque = true;
            control_loop(
                io,
                loop_state,
                loop_intents,
                params,
                PathBuf::from("/nonexistent/robotd.toml"),
                Duration::from_millis(5),
                noop_poweroff(),
            )
            .await;
        });
        tokio::time::timeout(Duration::from_secs(3), async {
            while state.ticks.load(Ordering::Relaxed) < 3 {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            intents.request_relax();
            loop {
                if let Some(e) = state.health().execution
                    && let Some(fault) = e.fault
                {
                    assert_eq!(e.state, "fault");
                    assert!(fault.contains("injected torque failure"));
                    break;
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert!(!state.health().healthy);
            assert!(state.health().degraded);
            assert!(!state.homed.load(Ordering::Relaxed));
            assert!(!intents.enabled());
            intents.request_relax();
            loop {
                if state.health().execution.is_some_and(|e| e.fault.is_none()) {
                    break;
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert_eq!(state.health().execution.unwrap().state, "limp");
            assert!(!intents.enabled());
        })
        .await
        .expect("fault must be published and cleared after successful relax");
        state.shutdown.store(true, Ordering::Relaxed);
        task.await.unwrap();
    }

    #[test]
    fn maintenance_command_blocks_same_tick_after_lease_ends() {
        assert!(maintenance_blocks_control(false, true));
        assert!(maintenance_blocks_control(true, true));
        assert!(maintenance_blocks_control(true, false));
        assert!(!maintenance_blocks_control(false, false));
    }

    #[test]
    fn an_explicit_studio_torque_off_survives_handoff_as_a_relax_request() {
        let (_dir, state) = state_over("");
        let intents = Intents::new();
        state
            .servo_maintenance_torque_off
            .store(true, Ordering::Release);
        let session = "studio-session".to_owned();
        *state.servo_session.lock().unwrap() = Some(ServoLease {
            id: session.clone(),
            peer: "uid:studio".into(),
            last_seen: Instant::now(),
        });
        let end = proto::Call::RobotServoSession(proto::ServoSessionParams::End {
            session_id: session,
        });
        let response = dispatch_with_peer(
            &state,
            &intents,
            proto::Id::Number(1),
            &end,
            Some("uid:studio"),
        );
        assert!(response.error.is_none());
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Relax)
        );
        assert!(!state.servo_maintenance_torque_off.load(Ordering::Acquire));
    }

    /// Enabling a policy that is not there must not power the joints either.
    ///
    /// `robot.enable` means "enable the policy", so bringing the robot up to run one that is disabled
    /// or would not load is work towards nothing — and on a release whose bundle is broken it would
    /// stand the robot up and then hold it there, which reads as working. A robot that should stand
    /// without a policy is what `robotd init` is for.
    #[tokio::test]
    async fn enabling_without_a_policy_leaves_the_joints_limp() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send(io.torque).unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert_eq!(rx.recv().unwrap(), None, "powered up with no policy to run");
        assert!(!s.homed.load(Ordering::Relaxed));
    }

    /// **`robot.init` powers the joints and ramps, with no policy anywhere.**
    ///
    /// This is the path CI could not reach before: `enable` requires a loaded policy, and there is no
    /// ONNX Runtime here. `init` deliberately does not, because standing up is a reasonable thing to
    /// ask of a robot with no walking network — which also makes the whole bring-up testable.
    #[tokio::test]
    async fn robot_init_powers_the_joints_and_ramps_home() {
        let mut resting = DEFAULT_POSITION;
        resting[0] = DEFAULT_POSITION[0] + 0.4;
        // `frozen`, so reported positions do not chase the targets: the ramp has to be driven by the
        // clock rather than by the robot appearing to arrive.
        let io = FakeIo::at(resting).frozen();

        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_init();

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send((io.torque, io.torque_writes, io.last_written))
                .unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (torque, writes, written) = rx.recv().unwrap();
        assert_eq!(torque, Some(true), "init did not power the joints");
        assert_eq!(writes, 1, "torque written {writes} times, not once");

        // Mid-ramp: commanded somewhere between where it was and home, not either end. The ramp
        // being real is the point — a jump straight to home is the lurch it exists to avoid.
        let written = written.expect("the loop must command something").positions;
        let (from, to) = (resting[0], DEFAULT_POSITION[0]);
        assert!(
            written[0] < from && written[0] > to,
            "commanded {} outside the ramp {from}..{to}",
            written[0]
        );
    }

    /// **`robot.relax` cuts power and goes back to the start**, so the next bring-up ramps from
    /// wherever the robot ended up rather than assuming it is still standing at home.
    #[tokio::test]
    async fn robot_relax_cuts_power_and_returns_to_limp() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_init();

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send((io.torque, io.torque_writes)).unwrap();
        });

        // Let the init land, then let go.
        while s.ticks.load(Ordering::Relaxed) < 3 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let ticks_at_relax = s.ticks.load(Ordering::Relaxed);
        intents.request_relax();
        while s.ticks.load(Ordering::Relaxed) < ticks_at_relax + 3 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (torque, writes) = rx.recv().unwrap();
        assert_eq!(torque, Some(false), "relax left the joints powered");
        assert!(s.protocol_restart_relaxed.load(Ordering::Acquire));
        assert_eq!(writes, 2, "expected one on and one off, got {writes}");
        assert!(
            !s.homed.load(Ordering::Relaxed),
            "still reporting homed after relax"
        );
    }

    /// **`robot.rebootMotors` cuts torque, reboots the named servos and returns to limp.**
    #[tokio::test]
    async fn robot_reboot_motors_reboots_the_named_servos_and_returns_to_limp() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_init();

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send((io.torque, io.reboots.clone(), io.last_gain))
                .unwrap();
        });
        while s.ticks.load(Ordering::Relaxed) < 3 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let at = s.ticks.load(Ordering::Relaxed);
        intents.request_reboot_motors(vec![7]);
        while s.ticks.load(Ordering::Relaxed) < at + 4 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
        let (torque, reboots, last_gain) = rx.recv().unwrap();
        assert_eq!(
            torque,
            Some(false),
            "the joints must be unpowered after a reboot"
        );
        assert_eq!(reboots, vec![7], "only the named servo is rebooted");
        assert_eq!(
            last_gain,
            Some(params.policy.gain),
            "the gain is written again after the reboot"
        );
        assert!(
            !s.homed.load(Ordering::Relaxed),
            "still reporting homed after a reboot"
        );
        assert!(
            !intents.snapshot().enabled,
            "a reboot must stop the policy asking to drive"
        );
    }

    /// Relaxing clears `enabled` too. Otherwise the very next tick sees a robot that was asked to
    /// drive, brings it back up, and the robot someone just let go of stands up again.
    #[test]
    fn relaxing_stops_the_policy_asking_to_drive() {
        let intents = Intents::new();
        intents.set_enabled(true);
        intents.request_relax();
        assert!(!intents.snapshot().enabled);
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Relax)
        );
        // Taken once: a bus transaction per joint is not something to repeat every tick.
        assert_eq!(intents.take_power_request(), None);
    }

    /// The last request wins. Asking to stand up and then to let go within one tick must not stand
    /// the robot up.
    #[test]
    fn the_later_power_request_replaces_the_earlier_one() {
        let intents = Intents::new();
        intents.request_init();
        intents.request_relax();
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Relax)
        );
    }

    /// The ramp itself, which is the part that decides whether a robot stands up or snaps.
    ///
    /// Tested directly because the loop cannot reach it in CI: bringing up requires a loaded policy,
    /// and there is no ONNX Runtime here. What runs on the board is this arithmetic plus one
    /// `set_torque`.
    #[test]
    fn the_home_ramp_starts_where_the_robot_is_and_ends_at_home() {
        let mut resting = DEFAULT_POSITION;
        resting[0] = DEFAULT_POSITION[0] + 0.5;
        let since = Instant::now();
        let bringup = Bringup::Homing {
            from: resting,
            since,
        };

        // At the start it commands where the robot already is: no step, no lurch.
        let first = bringup.homing_target(since).expect("ramping");
        assert_eq!(first, resting);

        // Halfway is halfway, per joint.
        let mid = bringup
            .homing_target(since + HOME_RAMP / 2)
            .expect("still ramping");
        assert!(
            (mid[0] - (resting[0] + DEFAULT_POSITION[0]) / 2.0).abs() < 1e-6,
            "{}",
            mid[0]
        );

        // And it ends — `None` is what promotes the state to `Ready`, so a ramp that never
        // finished would leave the policy permanently locked out.
        assert!(bringup.homing_target(since + HOME_RAMP).is_none());
        assert!(
            bringup
                .homing_target(since + HOME_RAMP + Duration::from_secs(1))
                .is_none()
        );

        // Neither other state ramps anything.
        assert!(Bringup::Limp.homing_target(since).is_none());
        assert!(Bringup::Ready.homing_target(since).is_none());
    }

    #[test]
    fn trial_homing_keeps_commanding_home_until_feedback_is_confirmed() {
        let since = Instant::now();
        let bringup = Bringup::Homing {
            from: DEFAULT_POSITION,
            since,
        };

        assert_eq!(
            trial_home_confirmation_target(true, bringup, since + HOME_RAMP, 0),
            Some(DEFAULT_POSITION),
            "the completed ramp must hold home while feedback settles"
        );
        assert_eq!(
            trial_home_confirmation_target(true, bringup, since + HOME_RAMP, 2),
            Some(DEFAULT_POSITION),
            "keep holding home until the third confirmed sample"
        );
        assert_eq!(
            trial_home_confirmation_target(true, bringup, since + HOME_RAMP, 3),
            None,
            "once confirmed, the normal ready/hold path takes over"
        );
        assert_eq!(
            trial_home_confirmation_target(false, bringup, since + HOME_RAMP, 0),
            None,
            "legacy profiles retain their existing ramp completion behavior"
        );
    }

    /// `1e400` on the wire parses as infinity. Folded into the EMA it is permanent — nothing
    /// finite climbs back out — and with the safety layer refusing non-finite targets, one bad
    /// `robot.move` would freeze the robot on its hold pose until reboot. Dropped instead.
    #[test]
    fn a_non_finite_command_does_not_poison_the_filter() {
        let mut ema = 0.5;
        slew(&mut ema, f64::INFINITY, 0.3);
        slew(&mut ema, f64::NEG_INFINITY, 0.3);
        slew(&mut ema, f64::NAN, 0.3);
        assert_eq!(ema, 0.5, "non-finite targets are dropped, not folded in");

        // And the filter still works afterwards: the next real command slews as always.
        slew(&mut ema, 1.0, 0.3);
        assert!((ema - 0.65).abs() < 1e-12, "{}", ema);
    }
}
