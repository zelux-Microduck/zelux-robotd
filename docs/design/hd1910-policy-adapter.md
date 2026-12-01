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
