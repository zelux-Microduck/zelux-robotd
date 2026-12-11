# HD1910 walk v2 adapter (2026-11-25)

This page owns the daemon-side mechanism. Model provenance, original evidence and the operator
validation plan live in zelux-policies/docs/DECOUPLED-MODEL-INTEGRATION.md and WALK-V2-VALIDATION.md.

## Contract and ownership

Explicit policy.profile=hd1910-walk-v2 (introduced in API 42; current API 43 driver
ownership is defined in [driver-control-session.md](driver-control-session.md)). The old v1 profile is rejected rather than silently
reinterpreted. The default native profile remains unchanged. Model digest, walk-only slots,
50Hz, Feetech, action_scale=1, head_lowpass=.5 and legs_lowpass=.7 are validated before loading.
The existing 61-observation/14-action pipeline retains raw previous action and one normalization.
No source calibration or FT6 decoder is copied over qingmu-a1. robotd remains the only UART owner.

## Driver behavior

Both explicit HD1910 profiles select the native RAM contract: 50 steps/s/count, with current velocity
and position from the same feedback block. The extra one-sample velocity delay was removed
on 2026-11-29 after comparing upstream HD1910 source; see [alignment notes](hd1910-runtime-alignment.md).
Generic STS phase-based units and P scaling remain separate.
Before torque-on, all joints must report torque OFF and mode 4. Snapshot P/D/I50..52 and
limit48..49 for all joints before writing RAM P50=5, D51=0, limit48=1000; verify every write.
Preload measured positions before enabling torque and verify torque readback. On normal relax,
confirm OFF before restoring the snapshot. Partial setup/restore failure retains restoration
state and refuses a fresh setup. No native EEPROM writes or inferred register conversion.

Snapshots are in memory, not crash-proof: killed processes and power loss cannot promise restore.
Required parameters reported in diagnostics are requirements; armed=true means successful setup
readback, not continuous monitoring or proof that torque is currently on.

## Control and protection

Trial startup clears policy intent. Init does not enable policy; actual home requires three fresh
samples within five degrees after the ramp. Timeout at eight seconds leaves
homed=false. Enable requires confirmed home and upright state. Once enabled, the fallen
verdict is telemetry, not a policy-disable condition: intentional rolls must keep running
through inverted poses. This does not add automatic get-up or bypass feedback protection.
Invalid observations, inference failure or non-finite targets disable policy and require explicit retry.
Read failures share the three-tick (60 ms at 50 Hz) coast window with the normal runtime.
Beyond that window, or while IMU is not ready, driving pauses at the last measured pose
without clearing policy intent; recovered feedback and IMU resume it. Short pauses below
200 ms preserve controller history and filters. Bus write failures log and retry next tick.
Homing is not aborted by one missing frame; only fresh feedback can confirm arrival.
The existing eight-second home confirmation timeout and explicit startup admission remain.
The extra .25rad/tick and .8rad-from-home envelopes have been removed; they are not part
of the compared runtime contract. Underlying joint-range checks remain.
Explicitly disabling policy resets the controller and returns to home; relax is a separate torque-off action.

Fresh motor voltage is distinguished from cached values. Trial low-voltage shutdown requires
raw and smoothed values below threshold with three distinct samples spanning two seconds.
Real low-voltage protection remains enabled. No physical cause of the previous shutdown is proven.

health.execution is additive/optional. Agent forwards it, Studio displays it read-only. Sensor
health, parameter setup, home and authorization to move are separate concepts.

## Ground recovery and standing standby (IPC API 49)

On the regular-foot HD1910 walking profiles, the virtual controller uses `robot.standUp` on its retained driver connection. The response identifies one request. Follow `robot.health.execution.ground_recovery` for posture assessment, recovery, standing confirmation, standby or failure. Duplicate presses during a request reuse its ID. `robot.init` retains its joint-homing semantics.

The control loop checks fresh joint and IMU feedback before arming from the measured pose. Each lying orientation has a separate acceptance entry in `[safety.ground_recovery].verified_postures`. The shipped list is empty. Enter only orientations qualified on the corresponding regular-foot hardware with the pinned HD1910 walk network. Controller or simulation tests alone do not qualify a physical start.

An individual duck can rest diagonally on its side. Each entry under `[safety.ground_recovery.measured_starts]` stores a face's stationary body-frame `gravity` vector and optional `activation_ms`. The measured direction must be within 45° of the named face. To match, the sample must also be within 45° of that face and within 5° of the reference. By default a reference supplements the standard 30° face cone. Set `require_match = true` to accept that face only within the measured window, including starts inside the standard cone. The face must already be enabled and the usual 200 ms stillness check must pass. A matched reference may select a 1000–2000 ms initial policy blend. Other admitted starts use 2000 ms. Standing confirmation still requires upright feedback and at least two seconds of policy activation.

While rising from a lying posture, each leg compares fresh feedback to its previous encoded write. After 200 ms continuously outside the default 0.35 rad tolerance, the controller holds that joint's last issued goal whenever the policy would push it farther ahead. The policy can still retract the goal. As the joint comes back within tolerance, the controller allows forward travel up to 2° beyond the tolerance from the current measurement until the policy request fits. This margin allows a stalled servo to trigger the existing tracking timeout. The per-joint `recovery_paced_mask` in `robot.walkTrace` identifies writes limited by this rule.

After 300 ms continuously outside tolerance, the controller checks the most recent 100 ms. The joint must have moved at least 2° toward the target and reduced its absolute error by at least 2°, with the error still on the same side. The controller repeats this check every tick and stops on the first failed check, or at 600 ms if the joint is still outside tolerance. Once granted extra time, the joint clears that episode by returning at least 2° inside tolerance or staying within tolerance for 100 ms. A stricter configured tracking tolerance or duration takes precedence. Standing confirmation uses the strict recovery limits, and ordinary walking uses the configured walk limits.

With `standby = "joint_hold"`, the controller checks upright posture, smoothly returns to HOME when needed, then verifies that the body and joints settle while holding. With `standby = "active_balance"`, the same walk network continues regulating posture with zero movement commands. `policy_active` reports that zero-command inference and `walk_ready` reports eligibility for a new driving request. Both modes gate motion on a fresh, explicit `robot.enable` carrying the matching `stand_request_id`. A failed request, lost driver connection or interrupted feedback requires a new operator action.

In joint hold, walking requires fresh HOME confirmation. In active balance, the controller verifies the supporting leg angles, joint speeds, torso posture and zero-command outputs before transferring the running network to the driver. Its action history and target filter carry through to the first fresh joystick command.

When a static hold already has torque and a confirmed write, Start keeps that target during assessment and uses it as the starting point of the HOME ramp. A joint settling under load can otherwise shift the commanded stance on every retry. After a feedback interruption during the ramp, a recent upright, stationary observation within the parking tracking tolerance can justify keeping the last issued static target. The request still fails and revokes walking permission.

During static stand-up, all joints follow the same interpolation toward HOME. Each joint's measured position limits how far the next command can advance. The controller takes a shorter step when only part of a control tick fits within the 4° lead and holds when the allowance is exhausted. A 1.5-second stall, a measured tracking error above 5°, or an eight-second HOME timeout ends the approach. The journal identifies the joint and measured and commanded angles on a stall or tracking error. The beak is excluded from stance tracking.

The [four-posture validation plan](../ideas/hd1910-ground-recovery.md) defines the hardware acceptance cases. The [HD1910 acceptance record](https://github.com/zelux-Microduck/zelux-policies/blob/main/docs/HD1910-GROUND-RECOVERY.md) documents each physical trial, its simulation results and the final settings on the tested duck. Update robotd, the Device Agent and Studio together to get the guarded web flow.

## Verification and limits

Unit/integration tests cover snapshot restore/partial failures, current feedback decoding, observation/action
bounds, and actual loop startup/init not enabling policy. policy-preflight loads the real model
without serial/IPC; synthetic inference is not upstream closed-loop equivalence or motion approval.
Actual hardware units/mode/parameters, electrical behavior, controller stability and recovery must
be verified separately. All candidate manifests retain motion_validated=false.

## Initialization failure closure (r3, 2026-11-25)

An explicit native init now writes torque OFF to every joint and reads every joint back before
snapshot/setup. It does not rely on an earlier relax or skip the existing mode-4/OFF gates.
This can release pre-existing load, so physical support is required before initialization.
An already armed native setup is not unnecessarily reconfigured; normal re-home stays in the
control-loop ramp path. Startup still performs no torque transition.

Every enable-stage failure (including snapshot, parameter write, position read, target priming
and partial torque enable) attempts OFF on all joints and restores saved RAM only after OFF
is verified. A failed OFF/restore retains available snapshots, clears armed and reports cleanup
failure; it is not proof of actual unloading. No EEPROM, guessed encoding or safety bypass.

Init/relax errors become persistent execution faults; health is degraded, not silently healthy.
A successful verified relax clears that fault and invalidates home; init requires explicit retry.
The safety log distinguishes requested from completed torque changes. Studio uses generic
execution-fault wording, because initialization can fail before any policy has run.

The field report shows ID20 not OFF at setup despite an earlier relax; register 40 matches the
pinned STS binding. It does not establish why the state changed or prove electrical reliability.
Hardware readback, firmware mode, power integrity and supported initialization remain acceptance
items. The r2 package is immutable and does not contain this fix; r3 must be rebuilt/deployed.

## Explicit exported skills (API 44)

`hd1910-skills-v1` extends the same driver/startup protections to explicitly selected sitstand,
roulade, ground-pick and left-kick exports. The existing walk-v2 profile remains walk-only;
upgrading code does not select or start a skill. Every optional path is explicit, model hashes
are pinned, and the teacher-only stand and missing-weight right kick cannot be selected.
The model bundle and operator instructions live in `zelux-policies/docs/SKILLS-INTEGRATION.md`.

`duck-control::deployment::Contract` parses each model's manifest-bound export, validates joint
order/home, command layout, firmware gain and filter semantics, and applies separately declared
runtime sidecars. This is per-network data, not a global hardware configuration. No IMU calibration,
physical ID assignment or software direction is copied from a model bundle.

The production scheduler uses that network's observation home, zero padding, raw previous action,
action scaling and optional EMA. Unfiltered skill exports bypass the gait's target filter; walk
keeps its explicit uniform deployment override. Sit/rise use posture flags, ground-pick uses a
phase, and zero-command skills use their declared windows and hold-chain semantics. Initialization
clears previous skills before HOME; an ordinary feedback reset preserves the seated state.
HD1910 init still completes the explicit home confirmation without implicitly running a seated-boot
policy. Native seated-boot behavior is unchanged.

`policy-preflight` now loads and exercises every selected network without opening serial or IPC.
The separate `rehearse-skills` example runs the production scheduler through all available skill
states with synthetic sensors. These checks prove loading, finite inference and scheduling only,
not successful hardware motion or closed-loop balance. Source verification flags remain unchanged.
