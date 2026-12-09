# Connection-owned driver control (API 43)

Implemented 2026-11-28; offline verification is not hardware motion acceptance.

## Contract

`robot.driverSession {"on":true}` claims driving on the current Unix socket.
Explicit acquisition may replace the prior driver. Socket identity, not a
caller-supplied UID/session string, is the authority. The old live socket is
revoked and cannot reacquire: it must close and open a new socket. Queries do
not acquire control. Revoked peer tombstones are removed on EOF.

Acquisition is serialized with movement dispatch and servo-maintenance claims.
It clears twist, body-pose active/offset, head command offsets and jaw opening before
new commands can be installed. Same-owner explicit re-entry is also a barrier.
RPC and notification intents share the guard. Emergency relax remains an
override and revokes driving, not a way to re-enable it.

`robot.driverSession {"on":false}` releases only the caller's lease. Release
from a revoked connection is an idempotent no-op and cannot clear a new owner's
intent. Release and current-owner EOF clear its modes, twist and jaw opening. In walk-v2, release/EOF also
disable policy through the existing measured-pose-hold contract. Neither
requests torque ON, HOME, or a replacement policy. Head clearing means neutral
command offsets, not measured position: an active controller may consume these
offsets with torque held. This is not unloading or proof of no head displacement.

`robot.stop` zeros velocity and preserves the driver's head, body and jaw settings.
`robot.enable(false)` in walk-v2 stops inference and holds measured pose.
`robot.park` (API 48) is the HD1910 driver's explicit stop. It ends inference,
holds the entry measurement until three fresh stationary samples, then ramps
to HOME for at least two seconds at up to 1 rad/s and confirms HOME from three
fresh samples. The approach requires an armed driver and upright body. Excessive
tilt or rotation, missing feedback, a failed write, or a joint falling behind
the ramp interrupts the approach. The loop holds the last measured pose while
torque is available. Relax and driver takeover cancel a pending
park. Parking cannot enable torque. A successful RPC acknowledges the request;
`robot.health.execution` reports `parking` during the transition and reports
a fault if the approach is interrupted.
`robot.relax` requests unloading via the hardware path. Accepted intent is not
proof of policy execution or actual hardware torque state.

## Client lifecycle

Agent verifies API 48 or newer with `hello` before taking the driver lease.
The release verifier checks the packaged Agent's API floor against the bundled
daemon. Older images can still be verified with their original clients.
Agent retains one driver socket for acquire, move, stop, enable, confirmation
and release. A daemon restart fails a pending operation rather than silently
reconnecting/resuming. Ready requires healthy, IMU ready, policy enabled,
execution state `policy`, driver armed, no fault and loop tick age <=100 ms.
Enable confirmation is bounded to 1.5 seconds; explicit park confirmation
allows five seconds for settle, ramp and feedback. Both use 50 ms polling during transitions
only. Failure retires the socket; no automatic reenable is performed.

Authenticated WebSocket session plus changing generation bind browser input.
Old off/stop/stick packets cannot affect a new owner. Async results and queued
RPCs check their generation/epoch. Studio ignores old mount/request completions,
releases late accepted leases and never resumes heartbeat on refocus alone.
Input made during enable confirmation is cleared rather than queued.
The 0.45-second deadman and conservative input limits remain unchanged.

`padd` participates using its retained socket and reconnects on explicit entry
after releasing its lease. A revoked live peer fails instead of silently
recovering authority. If its local lease mirror is still true after takeover,
acquire refusal follows the existing process-exit error path; no motion restarts
automatically. This is safe failure, not seamless physical-pad takeover.

## Routing and compatibility

API 42 → 43. The new mutating Robot method uses **Prompt**, the same lane as
movement intents. Relays must not split lease and movement onto different
sockets. BLE refuses it; updaterd rejects wrong-service calls; WebRTC permits
it on its per-session Prompt connection. Updater privileges are not expanded.
Version mismatch stays diagnostic; an older daemon's missing method fails.

Ship matching robotd/robotctl/padd and changed relay consumers with Agent and
Studio. Updating only the browser cannot establish this contract on old robotd.
Policy weights, calibration, direction, gains and trial limits are unchanged;
model motion validation remains false.

## Observability and acceptance

Studio separates local axes, Agent target, robotd requested/applied command,
limits, owner and fresh policy telemetry. These are not measured velocity.
Missing/stale feedback is unknown, not zero or successful driving.

Walk-v2 already disables automatic standing-network selection. The trial cap
remains 0.05 m/s; it is not raised to cross the native standing threshold. The
shared production selector is tested at and above that threshold.

Offline tests use fake sockets, byte streams and PTYs. The v1 collector's
bounded framing contract and source provenance are recorded in
[`ZELUX-PATCHES.md`](../../vendor/rustypot/ZELUX-PATCHES.md).
Deployment, static bus observation, init/unload verification and any supported
walking need separate authorization. Tests do not prove electrical reliability,
knee tracking, absence of stale wire replies or closed-loop stability.
