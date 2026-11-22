# Studio servo sessions and robotd bus ownership

当前阶段：Linux 自动化验证、ARM 候选构建与镜像版本锁更新完成，未部署；详见 [API v38 阶段报告](../test-results/servo-session-v38-20261122/README.md)。

## 2026-11-22：首次未归位维护入口修复（API v38）

实际设备总线、IMU 与 50 Hz 控制环正常，但策略文件缺失，尚未完成归位。旧维护门禁把正常运动的 homed/upright 条件作为调舵机前提，造成首次标定无法开始。策略不可用仍须报告，但不应阻止安全支撑下的独立舵机维护。

- Studio 点击“开始调舵机”须确认机体已固定支撑、转动区域无人接触；取消不发送请求。确认经 Agent、HAL、独立驱动传递到 robotd 的 begin.supported=true。
- 未归位或非站立状态仅在明确支撑确认后允许维护；未确认继续拒绝。正在运动/归位、关机、从未取得舵机反馈或反馈超过 250ms，确认也不能绕过。
- 进入不自动归位、不上扭矩、不启用策略。robotd 始终独占 UART；维护指令仍由其控制线程执行。执行时缺少新鲜采样或会话失效，拒绝执行。
- 退出维护必须等新鲜采样，将保持位姿和首拍目标均重置为当前反馈，不重放旧目标。
- robotd IPC 升级为 API v38；独立驱动升级为 1.4.0。必须配套更新 robotd/robotctl、Device Agent、独立驱动和 Studio，不能只换前端或 Python 文件后沿用 API v37 二进制。

支撑确认是操作员确认，不是软件检测到实体支架；它不代表机器人适合自主站立或行走。缺失 velstand.onnx 是独立的策略部署问题，本修复不伪造健康状态或下发动作。

Historical API v37 status (2026-11-22): Linux verification and API v37 ARM candidate build completed. The SSH identity blocker below is historical and resolved. Hardware acceptance remains pending; see [the current stage report](../test-results/servo-session-20261122/README.md) for logs, exact scope, artifacts and remaining checks. Earlier progress entries below describe their respective snapshots, not the current blocker state.

Status: implementation target · 2026-11-21

This page defines the boundary between Studio's servo page and `robotd`. Hardware bus ownership
remains governed by [`robotd-design.md`](robotd-design.md) §1.1; this page adds Studio maintenance
sessions without changing the single-owner rule.

## Incident and root cause

The Radxa Zero 3W servo bus is `/dev/ttyS2`. Device evidence showed it held by `robotd` (PID 29036,
reported by `fuser -v /dev/ttyS2`), while the current Studio path is:

```text
Studio → zeluxd servo.bus take → RadxaServo.take() → SerialLink(/dev/ttyS2)
```

The Agent still writes the legacy `/run/zelux/motiond.hold` signal. That cannot pause `robotd`, so
the Agent's second open fails with `EBUSY`. Stopping/killing `robotd` is not an acceptable fix: it
removes the control loop, and systemd restarts it and reclaims the port.

## Decision

**`robotd` remains the sole servo-bus owner for its process lifetime. Studio, Device Agent, CLI
clients and driver packages must not open `/dev/ttyS2` themselves.** A Studio debug session is a
mutually exclusive maintenance lease inside `robotd`. The Agent requests the lease and forwards
servo operations over local robotd IPC. All hardware transactions are serialized by robotd's
control thread through its `RobotIo`/protocol backend. The UART file descriptor is never transferred;
the feature does not stop services or invoke systemd/shell commands.

Before granting a lease, robotd rejects active motion/homing, then clears conflicting intents. During a lease it rejects motion intents,
and continues to own/arbitrate the bus. On end/expiry it samples fresh servo state before permitting
motion again; it never unloads torque or replays pre-session targets. If an operation cannot safely
be represented by `RobotIo`, extend that abstraction and its Feetech/Dynamixel implementations first;
a second Agent-owned UART handle is not a compatibility path.

## IPC contract

Add versioned robotd calls (Rust protocol types and method constants are the source of truth):

| Call | Behaviour |
|---|---|
| `robot.servoSession` with `{"action":"begin","supported":true}` | Validate control/safety state, stop conflicting intents, grant lease; return session ID, protocol and state. |
| `robot.servoSession` with `{"action":"command",...}` | Validate session, servo IDs, operation and register/value bounds; enqueue typed operation on bus-owner thread and return result. |
| `robot.servoSession` with `{"action":"end","session_id":"…"}` | Idempotently clear lease; sample fresh state before resuming control. |
| `robot.servoSession` with `{"action":"status"}` | Report authoritative lease/control availability and refusal reason. |

Use an unguessable session ID bound to the acquiring local IPC peer (at minimum UID plus connection
identity). Commands are typed allowlisted operations, never arbitrary paths, shell, protocol frames
or unbounded bytes. EEPROM writes retain Studio confirmation plus robotd validation. Every write
command carries required `eeprom` and `confirmed` booleans; API v37 rejects the v36 shape rather
than defaulting confirmation. `Safety::servo_maintenance` checks payload bounds and confirmation
before dispatch, while each backend independently enforces its register allowlist, EEPROM map,
and no-cross-boundary rule. Device Agent calibration paths explicitly mark zero/direction/limit
EEPROM writes as confirmed; the generic register UI must forward the operator's confirmation.
Cover all
current Studio operations: snapshots, register read/write, torque, synchronized goals, zero/direction
drafts, batch commit and undo. Do not equate `robot.relax` with releasing the bus.

## Agent and Studio adaptation

Keep Device Agent's `ServoDevice` and Studio `servo.bus`/`servo.*` command contracts. Replace the
Radxa implementation with a robotd IPC client: `servo_take` begins and stores the session ID; every
read/write/torque/sync/batch call uses it; `servo_release` ends it. Agent session state comes from
robotd, not local assumptions. After Agent restart it must query robotd and follow the orphan-lease
policy before writes. Unreachable/old robotd, expired session and peer mismatch are explicit errors;
there is never a direct-UART fallback. Studio need not expose socket/device details.

## Safety and failure rules

1. One lease only; same-owner begin is idempotent, another owner gets `busy`.
2. Reject/clear remote, policy and manual motion intents while debugging.
3. Define refusal behaviour for fallen, unconfirmed emergency-stop and unhealthy bus; never auto-disable torque.
4. Use a bounded control-thread queue. Full/timeout fails visibly; IPC latency cannot block 50 Hz control.
5. Agent/Studio disconnect uses finite TTL/heartbeat; expiry stops debug writes, samples actual state,
   then resumes control without torque-off or stale target replay.
6. Robotd restart/update never restores an old lease.
7. Log begin/command/end/refusal/expiry with session, peer, operation summary and result.

## Compatibility and release

This changes public robotd IPC: bump `duck-ipc-proto::API_VERSION` per repository policy and add
schema/examples/compatibility tests. An older robotd must produce “robotd update required” and refuse
writes; no direct UART fallback. The matching release contains robotd, Device Agent and, if needed,
robotctl diagnostics. Deploy robotd support before enabling Agent proxy calls, or atomically keep Agent
writes disabled until capability is advertised. Studio page-level commands stay unchanged.

## Development phases and acceptance

### A — robotd contract and bus seam

- Add typed methods/results, API version, schema, examples and robotctl diagnostics.
- Add bounded queue, lease lifecycle, peer authorization, intent arbitration and bus-thread execution.
- Add required `RobotIo`/Feetech/Dynamixel operations; unsupported backends fail explicitly.
- Test lease exclusivity, permissions, ranges, serialization, timeout/full queue, expiry and transitions.

### B — Agent proxy

- Implement robotd socket client and explicit version/error mapping.
- Replace Radxa HAL direct `SerialLink` with robotd calls for every Studio-used operation.
- Verify no Agent lifecycle path opens the physical servo port; preserve simulated HAL tests.

### C — integration/release closeout

- Run Rust proto/bus/control/socket/CLI suites, Agent module/bridge tests, format and static checks.
- Device test: `fuser -v /dev/ttyS2` shows only robotd throughout begin, live read, tune, undo and end;
  motion resumes after release with no second owner or unintended torque-off.
- Document deploy order, rollback and remaining hardware validation. If device acceptance is pending,
  mark code complete but hardware validation pending and provide one consolidated test plan.

## Incident evidence / status

On 2026-11-21 device output showed `/dev/ttyS2` held by root `robotd` PID 29036 and `robotd.service`
active with a 50 Hz loop. Studio's direct Agent open failed with `Device or resource busy`, matching
the code. Separate occasional servo sync-read CRC/parse errors appear in robotd logs; do not mask them
as lease success or expand into wiring diagnosis without evidence.

Initial incident evidence is retained above as historical context; the current implementation progress follows.

## Implementation progress — 2026-11-22

The design contract and initial robotd foundation are now present in the working tree:

- `duck-ipc-proto` defines API v37 and typed `robot.servoSession` status/begin/end/command actions.
- `RobotIo` has a maintenance seam; Feetech implements a bounded typed command set (snapshot, register read/write, torque, synchronized goals) with ID/range/register validation.
- robotd has a bounded control-thread request queue and a session token lifecycle. The 50 Hz loop now services queued commands on the bus-owning thread, suppresses its normal goal write while a session is active, and rebases the hold pose from the next fresh sample after release.
- `cargo check -p robotd --target x86_64-unknown-linux-gnu` passes on the Windows development host. `cargo test -p duck-ipc-proto` could not run in this shell because a native `cc` linker is unavailable.

Current implementation state and verification:

- `duck-ipc-proto` defines API v37 and typed `robot.servoSession` status/begin/end/command actions. `cargo test -p duck-ipc-proto` passes (52 tests).
- `RobotIo` exposes the controlled maintenance seam. Feetech STS and Dynamixel backends both implement snapshots, register access, torque and synchronized goals over their already-open bus handle. `cargo test -p duck-control` passes (109 tests).
- robotd queues operations to the bus-owning 50 Hz control thread, suppresses ordinary target writes for the lease, rejects motion notifications and requests, drains queued one-shot actions, and rebases from fresh positions when the lease ends or expires.
- Lease ownership binds Linux peer UID and a per-connection nonce; same-connection begin is idempotent, commands refresh a 4-second TTL, and expiry returns control to robotd. The Device Agent maintains that IPC connection, and its real hardware mode has no serial fallback.
- `zeluxd.service` already belongs to the `robot` group, matching robotd's `root:robot` mode `0660` socket.
- Verification on this Windows host: Agent proxy tests pass (3), Python sources compile, `cargo check -p robotd --target x86_64-unknown-linux-gnu` passes, proto and control tests pass. Full robotd tests cannot compile on Windows because production modules use Unix sockets/signals and Unix-only APIs; ARM/Linux build and robotd Linux test suite remain to run on the Linux build host.

Open before declaring the goal complete: execute the robotd/Linux test suite (including the new
lease-expiry regression); add/run backend-level allowlist/bounds tests for Feetech and Dynamixel;
verify Device Agent stop/disconnect/reconnect cleanup behavior on Linux; assemble a version-matched
release and verify rollback; then complete the consolidated device acceptance plan. The Agent has no
direct-UART fallback and rejects unsupported protocol interpretations; a lost IPC connection is
currently reclaimed by the robotd TTL. No hardware acceptance has been performed. Keep deployment
on hold until the matching robotd + Agent release passes Linux verification.


## Follow-up implementation closeout — 2026-11-22

Additional code review tightened three edges found during implementation:

- robotd's maintenance arbiter rejects request and notification forms of all posture/torque-changing
  controls, including look/stop, power, shutdown, skills, theremin/chorale, policy and mode changes.
  It drains pre-existing one-shots, neutralizes continuous intent and stops active audio-driven
  head/mouth effects while the lease is held. Read-only health/status and explicit lease release remain available.
- The servo-session result reports the configured bus protocol. Device Agent currently supports the
  Feetech Studio register/snapshot interpretation; it explicitly declines unsupported protocols and
  releases the lease rather than treating their raw register blocks as Feetech data.
- If Agent's first snapshot fails after begin, it best-effort sends end, closes the connection, and
  clears local taken state. If communication itself is lost, robotd's bounded lease TTL remains the
  final cleanup mechanism.

Added Agent regression coverage for snapshot-failure cleanup and unsupported-protocol release.
Verification on this Windows host: `cargo check -p robotd --target x86_64-unknown-linux-gnu` passes;
`cargo test -p duck-ipc-proto` passes (51), `cargo test -p duck-control` passes (109), and Agent
proxy tests pass (5). `cargo fmt --check` reports pre-existing formatting differences elsewhere in
the workspace; the modified Rust files were individually formatted. The focused robotd Linux test
could not build its native `aws-lc-sys` dependency because `x86_64-linux-gnu-gcc` is unavailable.
SSH to the previously offered Linux build host stopped at host-key verification; do not disable that
check. ARM/Linux robotd tests and consolidated hardware acceptance remain pending.

The unified staged device/release checklist is in
[`../test-plan/servo-studio-session-acceptance.md`](../test-plan/servo-studio-session-acceptance.md).
The current protocol source reports API v37; deploy the matching robotd and Device Agent together.
On 2026-11-22 the full Device Agent unittest suite passed (162 passed, 2 optional-driver
tests skipped); the five focused robotd-proxy regressions also passed.

## Safety closeout — 2026-11-22

The v36 register-write contract accepted a defaulted `eeprom` flag, both protocol backends ignored
that flag, and the Device Agent's generic `confirm:true` check did not cover internal trim, direction,
commit or undo paths. API v37 makes both `eeprom` and `confirmed` required. The robotd bus-owner
boundary validates bounded payloads and requires confirmation for persistent writes before backend
dispatch. Feetech STS and Dynamixel XL330 backends each validate their write allowlist, persistence
map, address-space bounds and EEPROM/RAM boundary independently. Agent generic writes forward the
operator confirmation, while calibration-owned EEPROM writes explicitly confirm their intent.

Verification on 2026-11-22: protocol tests 52 passed; control tests 113 passed; focused Agent proxy
tests 8 passed. `cargo fmt` ran on changed Rust files. The robotd integration suite remains unrun on
this Windows host because its account/socket dependencies require Unix APIs; Linux build-host tests,
ARM release rebuild and physical-device acceptance remain required before deployment.

Current API v37 release-build follow-up: Windows `cargo check -p robotd --target
x86_64-unknown-linux-gnu` passes, but `cargo build -p robotd --release --target
aarch64-unknown-linux-gnu` cannot finish because the target linker `cc` is not installed. No usable
WSL distribution, Docker, Zig or AArch64 Linux linker is available locally. The prior ARM release
artifact predates API v37 and must not be deployed as this version. `192.168.2.110` has no trusted
SSH host-key entry; first compare its console fingerprint from `sudo ssh-keygen -lf
/etc/ssh/ssh_host_ed25519_key.pub`, then run the fresh build and Linux tests on that host.

`cargo test -p duck-ipc-proto` passed (51), `cargo test -p duck-control` passed (109), and
`cargo check -p robotd --target x86_64-unknown-linux-gnu` passed. The first ARM test-target
preparation exposed missing `updater::ipc` match arms for the new robot calls; those calls now
explicitly route to the robotd-owned endpoint, and the ARM robotd release build passes. With a
temporary Zig `ar` wrapper, `cargo test -p robotd --no-run --target aarch64-unknown-linux-gnu` now
compiles the unit-test, single-instance, and updater-gate harnesses. No AArch64 emulator is installed,
so these harnesses have not executed; the Linux robotd tests remain pending.

The build host responds on SSH port 22, but its key is absent from local `known_hosts`; without a
trusted fingerprint confirmation no login attempt has been made. This is the remaining route to
executing the Linux suite; cross-built ARM tests are not treated as executed tests.

Session cleanup now also happens synchronously when the owning IPC handler exits: its connection
guard clears only the matching lease and releases robotd's maintenance arbitration immediately.
The 4-second TTL stays as a fallback for a stuck handler. A Unix-socket EOF regression test was
added, and the ARM robotd test harnesses were rebuilt successfully after this change; execution is
still pending a Linux/AArch64 runtime.

Rust tests cannot execute on Windows because robotd and its dependencies use Unix-only APIs. A
direct Linux-target `cargo test` also needs the unavailable `x86_64-linux-gnu-gcc`; ARM test binaries
are compiled but not run. The whole-workspace `cargo fmt --check` still reports unrelated existing
formatting differences. Linux test execution and hardware acceptance remain open, so the goal is
not complete.
