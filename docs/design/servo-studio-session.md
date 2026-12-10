# Studio servo sessions and robotd bus ownership

## Maintenance profile and center preview (API v47)

Under a maintenance lease, `center_profile` returns the active adapter's capabilities,
joint IDs and logical names in runtime order, and its position and offset limits. The
HD-1910 adapter recognizes model 10/31 with little-endian registers during the existing
startup census. It reports the Microduck layout only when all models and the physical ID
mapping match. A mixed bus can still preview a recognized servo individually.

`center_preview {servo_id}` performs only register reads. It verifies the selected
servo, checks torque, speed, position mode and limits, and returns both the displayed
single-turn position and the original feedback word. Pass `offset`, `planned_offset`
and `raw_pos` as the existing `set_offset` command's `expected_offset`, `offset`
and `expected_position`. The write rechecks the servo and its full-angle position.
To revalidate a batch before its first write, pass both `expected_offset` and
`expected_position` to each `center_preview`. The offset must match exactly. The
signed feedback may differ by at most two ticks, including across zero. A full turn
is a different position. A successful recheck returns the original planned values.
Restoring an explicit backup keeps the saved offset and omits `expected_position`.
Clients need API v47 for these read-only commands. Results use UTF-8 JSON in the session's
existing `data` field.

## 2026-12-02：舵机总线协议选择（API v45）

### 离线首次配置（2026-12-02）

robotd 停止时，Studio 仍可读取、选择并保存总线协议，无需用户编辑文件。
Agent 仅在连接 robotd socket 阶段明确收到不存在或连接拒绝时，才访问固定的
`/run/zelux/robot-config.sock`。已连接后发生错误、超时、权限错误或请求结果
不明时不切换通路、不重放写入；自定义 robotd 配置/socket 不使用固定路径离线入口。

独立 root 服务 `zelux-robot-configd` 仅接受 status/save，不接受文件路径、
串口、命令或启动/重启请求。socket 为 root:zelux 0660；Agent 本身仍不能写 /etc。
辅助服务确认 systemd 的 robotd 为 inactive/failed，再执行固定安装路径的
`robotctl servo-config`。CLI 持有与 robotd 相同的 socket.lock，运行或启动中的
robotd 会使离线操作拒绝；保存复用参数库的配置锁、旧协议比较、完整候选配置
校验和原子替换，仅修改 bus.protocol，保留其他配置与注释。无总线访问。

离线状态明确返回 runtime=null、daemon_running=false、pending_start=true、
pending_restart=false。Studio 显示“未运行，下次启动生效”，保存后不要求先卸力，
不显示重启确认、不自动启动 robotd。此状态不代表硬件已就绪。
运行中保留以下 API46 安全重启流程。

部署必须同时包含新 robotctl、Device Agent、Studio，以及 device-image 的辅助脚本、
systemd 单元和安装启用步骤；只更新网页或 Agent 不能提供离线配置能力。

Studio 舵机页顶部“舵机协议”通过 Agent 的 `servo.protocol` 调用 robotd 的
`robot.servoProtocol`。支持 `feetech-sts` 与 `dynamixel2`，作用于整条总线，
不是逐舵机设置。对话框区分运行中协议、已保存协议及待重启状态。

- `action=status` 返回 `zelux.servo-protocol/v1`，不访问舵机寄存器。
- `action=save` 要求 `protocol`、上次读取的 `expected` 协议及 `confirmed=true`。
  驾驶、策略执行或维护总线会话活动时拒绝保存。robotd 持配置锁比较旧值，
  完整校验候选配置后原子保存；不兼容的策略或 IMU 配置不会落盘。
- 仅修改 `[bus].protocol`，保留串口、波特率、方向、中位及标定配置。
  不探测串口、不写 EEPROM、不热切换、不自动重启。
- HD1910 策略和 qingmu-a1 IMU 要求飞特协议，不能只切换协议字段。
  Dynamixel 运行后端可选，但 Studio 寄存器维护适配器目前仅支持飞特 STS。

### 2026-12-02：安全应用协议（API v46）

保存后单独弹出“待重启生效”，确认按钮为“安全重启 robotd”；取消后可重新
打开“舵机协议”进入此窗口。保存本身仍不重启。
`action=restart` 要求 `expected`（保存协议）、当前 `instance_id`、
`confirmed=true`、`supported=true`（确认机械支撑及舵机断电）。
robotd 校验配置和进程未改变、确有待应用协议、无驾驶控制权、无维护会话、
未运动、最近控制循环正常且显式卸力已完成。原生配置同样需要显式卸力；
初始化、启用策略和维护会话会清除卸力凭据。
检查通过后延迟请求 systemd 仅重启 `robotd.service`，不重启主控。
网页等待新 `instance_id`，并检查运行协议、保存协议一致且无待重启标记；
超时或不一致仅提示未确认，不自动重试重启、不初始化、不启用策略。
这项确认不等于舵机硬件通讯或运动验收。

需同时部署 Studio、Agent 和 API46 robotd。保存后运行中后端保持不变；
实际更换硬件时断开舵机电源，通过安全部署流程重启并验证，再允许运动。
这不是型号、接线、电压或策略兼容性的自动转换工具。

验证：IPC 与参数测试、Studio 协议交互测试、Agent 转发测试，以及 Linux
robotd 的保存不改变活动后端回归测试。实机切换协议验收另行执行。

## 2026-11-24：逐舵机软件方向配置（API v40）

Studio 每颗舵机卡片增加“配置方向”，页面顶部提供“应用软件方向”。配置方向是机体关节坐标与舵机刻度的符号约定，不是舵机相位寄存器，也不改变中位偏移。当前仅对已验证的 feetech-sts 后端开放，不推测其他型号的实现。

方向唯一真源为 robotd.toml 的 bus.feetech.directions。顺序固定为左腿 20–24、头颈 30–34、右腿 10–14，按明确 ID 映射编辑，不能用 Studio 的右腿优先列表下标直接写入。每次只改一颗，其他方向、p_scale、IMU 和未知配置保持不变。

新增 robot.servoDirections，公共类型定义在 duck-ipc-proto：

- action=status：返回 schema=zelux.servo-directions/v1、ids、saved、runtime、pending_restart。
- action=save：需要 servo_id、direction（+1/-1）、expected（上次读取的完整 saved 列表）、confirmed=true。持有现有配置文件锁，比较 expected 后原子保存；不热切换方向，不执行总线写入。
- action=restart：需要 expected 和 confirmed=true。拒绝陈旧配置、无待应用配置、模拟运行、维护会话未退出或不符合现有安全重启条件的请求。仅能请求固定的 robotd.service 重启，不接受服务名、命令或目标路径。

Agent 的 servo.direction 只校验并转发到 robotd IPC，不打开串口、不写 /etc/robot、不维护第二套有效方向。旧 servo_calib.json 草稿中的 direction 不再作为界面“当前生效方向”；只有主控逐关节 model_direction 可显示为运行方向。

BLE 与媒体远程路由明确拒绝方向管理和连接绑定的维护会话。本轮同时补齐旧维护会话在这两个穷尽匹配表中缺失的拒绝项，不扩大已有远程控制权限。

启动时冻结 runtime 方向，saved 与 runtime 分别展示。保存成功不代表已生效；请求重启成功不代表服务已恢复。用户须在恢复连接后重新打开配置核对两者一致。保存后若改回运行方向，pending_restart 会清除，无需重启。

现有双向换算保持不变：robotd 将原始刻度转换成关节弧度，控制目标使用逆变换。Studio 收到 robot.state.joints 时直接显示，绝不重复乘方向；维护刻度回退路径仅乘一次 model_direction。原始 0–4095 刻度滑块仍然表达硬件刻度，不伪装成关节弧度滑块。

本次不自动反转 30/31，也不改其他设备的已保存配置。用户确认实际安装后分别选择方向、保存，再固定支撑机体并显式应用。不能仅为修饰三维模型而盲目更改腿部控制方向。

部署需要配套 API v40 robotd（同包重建 robotctl）、Device Agent 和 Studio。独立舵机驱动继续消费主控快照，无需新建总线节点。旧主控缺少此方法时明确提示升级，不回退直接抢占 UART。本轮未自动部署到机器人。

测试步骤见 [软件方向验收](../test-plan/servo-software-direction-v40.md)。

## HD-1910 中位偏移编码（2026-11-23 实测更正）

当前 HD-1910 固件的 register 31 使用 bit15 符号、绝对值不超过 2047；不能套用其他 STS 型号的 bit11 定义。中位换算保持 present=(encoder-offset) mod 4096，因此 new_offset=old_offset+present-2048，取合法单圈代表值，不能表示的半圈边界拒绝。软件模型方向不参与原始寄存器换算。

现场证据：24 号原位置 1956、原偏移 +46；误把 -46 写成 0x082e 后读回 4004，正好等于 (1956+46-2094) mod 4096。正确编码为 0x802e；10 号 0x8063 解码为 -99。Agent 内置适配、独立驱动和 robotd 维护路径统一按此型号定义，其他型号必须独立验证。

写入仍要求有效维护租约、卸力、静止及偏移/位置比较，保持 EEPROM 锁和写后读回/失败回滚。恢复先验证整批文件与硬件状态，当前值已等于备份则不写，成功后归档原备份再清除活动记录。不自动转换未知寄存器数据。详细事故过程见 [中位读回修复记录](servo-center-readback-fix-20261123.md)。


此前阶段：API v39 功能合入与 ARM 候选构建完成，记录见 [v39 构建与验收记录](../test-results/servo-merge-v39-20261123/README.md)。当前 v40 软件方向配置的验证范围见本页顶部及对应验收计划。

## 2026-11-23：HD-1910 中位校准与滑块合入（API v39）

既有连接绑定的维护会话保持不变，不新增全局调试路由。新增受限 command.op=set_offset，字段为 servo_id、expected_offset、offset、expected_position（可为 null）和必须显式提供的 confirmed。偏移限制 -2047..2047。仅 Feetech HD-1910 维护后端实现；Dynamixel 明确拒绝该型号专用操作。

执行前必须已有本客户端维护会话和新鲜采样；总线线程进一步确认扭矩已关闭、偏移等于 expected_offset、速度足够低；非空 expected_position 需与当前位置相符。解锁、写入、偏移回读、中心位置回读、失败回滚及重新上锁均在总线所有者中完成。不自动加力。空 expected_position 用于确认后的原偏移恢复，不执行中心位置2048断言。

滑块复用 sync_goals；Feetech 从42写 position/time/speed六字节，速度位于46。显式开启扭矩前以最新位置设定保持目标。快照增加逐关节 model_direction，来源为主控方向配置；不以固定负号推导所有型号。

Agent 在任何中心写入前持久保存备份；连续成功校准合并备份且保留首次偏移，失败保留恢复依据并阻止覆盖。restore 需再次确认并保持卸力。EEPROM 泛化写入保留 confirmed 校验、型号宽度/持久性校验和卸力前提。寄存器锁不开放为任意用户写入口。

此能力要求配套 API39 robotd/robotctl、Agent1.7.0、驱动1.5.0、Studio1.4.0。旧会话形状保留；缺失新操作/方向数据必须明确拒绝，不能回退抢 UART。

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

During a supported HD-1910 maintenance session, `servo.pose` starts at measured positions.
The Agent checks all fifteen position modes and hardware limits before enabling a group.
It advances at most two joints at a time. Each incremental goal is within 32 encoder
ticks of both the latest measurement and the preceding command. Samples are spaced
at least 40 ms apart during motion, including time spent reading and writing the bus.
Feetech torque-on verifies the preloaded hold goal before enabling the selected IDs.
Studio reports arrival after issuing the exact final goals and confirming every joint
on two fresh samples. The normal tolerance is 16 ticks (1.4 degrees). A residual of
17–22 ticks also qualifies after 250 ms of stable position (within two ticks of its
first reading), zero reported speed and at most 10% absolute reported load. Missing
load or speed feedback disables this allowance. The same checks apply to joints
already holding their final goals. A joint from an earlier group
can briefly drift outside that window. An error greater than 32 ticks, or a drift
lasting 1.5 seconds, stops the move. On a stall, loss of feedback or loss of the requesting connection during
motion, the Agent stops advancing and requests verified torque-off. An explicit stop,
release or relax takes over the final torque state.

## Safety and failure rules

1. One lease only; same-owner begin is idempotent, another owner gets `busy`.
2. Reject/clear remote, policy and manual motion intents while debugging.
3. Refusing entry or ending an idle lease preserves the existing torque state. A fault during a
   running supported pose uses the verified torque-off procedure above.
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
