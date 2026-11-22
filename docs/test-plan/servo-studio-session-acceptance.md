# Studio servo maintenance session acceptance

Date: 2026-11-22  
Status: Linux tests and ARM candidate verification completed; device acceptance pending

## API v38 新增验收（本次部署使用此版本）

1. 配套部署当前 Studio、Agent、独立驱动 1.4.0 和 API v38 robotd/robotctl；不使用下文历史 API v37 候选包。
2. 固定支撑机体，无需先归位或启动策略。点击开始，取消确认不接管；确认后应成功，不能出现自动归位、自动加力或关节跳动。
3. robotd 仍为 /dev/ttyS2 唯一所有者；维护期间普通运动指令继续拒绝。正常退出及断连后不回放旧目标。
4. 软件回归验证未确认未归位/倒地、运动/归位中、关机、无反馈与过期反馈的拒绝，不通过驱动真实机器人运动来制造危险条件。
5. 先只读检查在线数量和位置，再按原验收计划在支撑条件下测试。缺失策略模型不得为此自动启动运动。

## Acceptance objective

Confirm that Studio servo debugging reaches `robotd` through Device Agent's `robot.servoSession` IPC and that only `robotd` owns `/dev/ttyS2`. During maintenance, normal control must not overwrite debug commands. On normal end, client failure, or robotd restart, old targets must not resume and torque must not be automatically disabled.

Run the bench checks with the robot stationary and safely supported. Do not test with a walking robot and do not stop robotd as a way to release the bus.

## Phase A: release and static verification

1. On the Linux build host, check out the matching `zelux-robotd`, `zelux-device-agent` and `zelux-device-drivers` revisions and record commit IDs.
2. Run the complete robotd Linux tests, `duck-ipc-proto` and `duck-control` tests, and the Agent unittest suite.
3. Build the Radxa Zero 3W ARM release. Confirm robotd uses API v38, and Device Agent and the selected independent servo driver forward the explicit support confirmation; the packaged driver must be 1.4.0.
4. Verify API v36 register-write payloads without `confirmed` are rejected and API v37 calibration writes require explicit confirmation.
5. Record binary versions, SHA256 digests, build logs, and test summaries. Stop if any test fails; do not deploy.

## Phase B: device baseline before deployment

Save the output of:

- `systemctl status robotd zeluxd --no-pager -l`
- `sudo fuser -v /dev/ttyS2` — only `robotd` should own the UART.
- `robotctl health` — check control loop, bus, and IMU. Stop if unhealthy and record the reason.
- Confirm `feetech-sts` configuration and no active motion intent in Studio.

Preserve the current release for rollback. Follow repository deployment guidance: deploy robotd first, then the matching Device Agent and independent driver package. Restart services and recheck the baseline. Do not start another serial driver or run `robotctl init` manually.

## Phase C: normal Studio session

1. Click “Start servo adjustment” in the servo page. It should read servo IDs/registers without `/dev/ttyS2` busy errors.
2. While the session is active, run `sudo fuser -v /dev/ttyS2` again. The only owner must remain `robotd`.
3. Observe for at least 30 seconds. The robot must remain stationary and must not react to competing motion, head, pose, skill, mode, restart, or shutdown controls. Verify rejection/no motion only; do not intentionally trigger dangerous actions.
4. Perform one register read, one harmless RAM parameter change restored to its original value, and one position adjustment returned to zero. Do not actually write EEPROM, ID, baud, direction, or limits in this hardware acceptance.
5. End/release the session. Confirm torque remains engaged, no sudden relaxation occurs, and robotd resumes from fresh sampled state. Motion must require a new operator enable/action; old actions must not replay.

## Phase D: contention, failure, and recovery

Record each result independently with timestamps and logs:

- A second Agent/client tries to acquire: expect busy/refusal; the original session continues.
- Send motion IPC in both request and notification forms during maintenance: expect rejection/ignore, with no delayed action.
- Force-close Studio/Agent or break IPC: no uncontrolled motion or torque-off. Owning IPC EOF releases the lease immediately; a stuck connection is reclaimed by the 4-second TTL. Resume only from a fresh servo sample, never by replaying old targets.
- Restart robotd during maintenance: an ordinary update must be refused before restart. If forcibly terminated for this test, its lease must be gone after startup and no old debug command may resume. Check that only the new robotd owns `/dev/ttyS2`.
- Fail the initial snapshot or break IPC mid-operation: Agent UI must show failure and return to not-taken; robotd must explicitly release the lease or reclaim it at TTL expiry.
- After each recovery, verify Studio refresh, reacquire, and release all work.

## Pass criteria

- Linux build/tests pass and release artifacts/API compatibility are traceable.
- Agent/Studio never opens `/dev/ttyS2` directly; robotd remains the sole owner (except the brief transition during robotd restart).
- Competing controls cannot race maintenance writes. On release there is no old-target replay, unexpected motion, or torque-off.
- Normal release and broken connections both reclaim the lease within the defined TTL; a new session can be started.
- IPC EOF from the owning Agent releases the maintenance lease immediately; TTL is fallback only.
- The report includes command output, relevant logs, deployed versions, and pass/fail per item. Any unexpected motion, torque-off, or second UART owner is an immediate failure: cut motor power and stop acceptance.

## Current verification and remaining acceptance

The SSH identity blocker was resolved on 2026-11-22 using the host ED25519 fingerprint supplied by the user. The matching current worktree was uploaded to a separate Linux build directory.

- Linux tests: 345 passed, 9 ONNX-dependent tests ignored; robotd unit, single-instance and updater-gate suites passed.
- Agent full unittest run: 165 total, 163 passed, 2 optional-driver tests skipped; focused servo proxy tests: 8 passed.
- ARM robotd + robotctl release build passed using the pinned glibc 2.31 target. The candidate package includes ONNX Runtime and passed file-manifest checks; its downloaded SHA256 matches the builder.
- ARM QEMU startup/API v37 and unhomed maintenance refusal smoke passed. An earlier smoke expected an unhomed fake robot to acquire a lease and failed; that failed attempt is retained, and no safety gate was weakened.
- No robot deployment, real-UART ownership observation, physical-servo operation, full ARM lease lifecycle, or hardware acceptance was performed. The ONNX inference tests were not executed.
- This is a working-tree candidate, not a committed/published image release. Deploy the matching Device Agent only through the existing release process and retain a rollback package. Phase B–D remains pending.

Detailed logs, source snapshot SHA256 and candidate package hashes are recorded in [the stage report](../test-results/servo-session-20261122/README.md). It supersedes earlier Windows-only verification/blocker notes in the design timeline.

## Results

| Phase | Date | Version/commit | Result | Evidence/notes |
|---|---|---|---|---|
| A: build and tests | 2026-11-22 | API v37, current worktree | passed within stated scope | Linux suites passed; ARM candidate built and startup smoke passed. 9 ORT tests ignored; see report for exact provenance and failed exploratory smoke. |
| B: deployment baseline | pending | | pending | No deployment performed. |
| C: normal session | pending | | pending | Physical device required. |
| D: failure recovery | pending | | pending | Physical device required. |

## Follow-up: selected independent driver path — 2026-11-22

A device trace confirmed that the new Agent builtin file was deployed, but HAL selected the independent `zelux_drivers.radxa.servo` implementation which still opened the UART. That production path is now fixed in drivers 1.3.1. The earlier ARM build report alone did not cover this selected package path. See [the driver closeout](../../../zelux-device-drivers/docs/servo-robotd-ipc.md) for added factory-path tests, the remaining fan cross-layer test failures, and deployment checks. A robotd-only update or replacing only Agent builtin servo code does not deliver this correction.
