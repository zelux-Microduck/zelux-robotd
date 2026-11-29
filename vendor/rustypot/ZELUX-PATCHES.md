# ZELUX local rustypot 1.6.0 patch

This directory preserves the upstream 1.6.0 source and Apache-2.0 license.
The workspace patches crates.io to this path so builds include the fix.

Upstream provenance: crates.io `rustypot` 1.6.0, repository
`https://github.com/pollen-robotics/rustypot`, upstream commit
`02cb147c939c915fbe8e978b946469bd5200da66` (registry `.cargo_vcs_info.json`).
The upstream Apache-2.0 LICENSE is retained. This is not an unverified copy of
an A7Z runtime or a board-specific grouped-read implementation.

Initial local change: protocol-v1 status headers validate the expected sender and a
minimum payload length before using the header length to read more bytes.
The recorded headers `FF FF 00 16` and `FF FF 00 15` must fail immediately,
not consume bytes from the following servo reply. The transaction still
fails, and the robot trial still disables policy on missing feedback.
That initial patch added no retry or scanning. The bounded sync-read follow-up
below supersedes its sync-read path. Protocol-v2 framing is unchanged.

Regression tests cover recorded shifted headers, short headers, short payloads,
invalid lengths, wrong IDs, checksum rejection and consecutive complete frames.
Run: `cargo test -p rustypot --lib` from the workspace root.

This is framing hardening, not proof of the source of corrupted bytes and not
a fix for the separate knee tracking problem. Validate on hardware with policy
disabled before attempting any supported motion test.

## Follow-up after r8 static test

The 2026-11-26 16:34:52 device log still reports a parsing failure. Errors now
include sync-read address, requested length, reply index, expected ID, header
rejection reason, and received bytes on incomplete reads. Only already-read
bytes are reported; there is no diagnostic bus request or transaction retry.
The original I/O error kind is retained. Complete-packet validation failures
include the bounded frame bytes. A malformed v1 marker is rejected rather than
asserting and terminating the process. Tests cover fragmented reads and timeout
without retry. This does not claim to eliminate the source of bus corruption.

## Bounded v1 sync-read collector (2026-11-28)

Only protocol-v1 sync-read uses the new collector. It validates nonempty, unique
IDs and request lengths before serial access; clears queued input with one
serial input-clear operation; sends exactly one request; and shares the caller's
original timeout across writing and all reads. The timeout is restored on success
and failure. There is no transaction retry or additional diagnostic bus traffic.

Marker search is bounded by a shared `256 + 2 * IDs` byte budget. Frame length
must match the requested register span before allocating a payload. Requested IDs
may arrive out of order; output is reordered to request order. An identified
wrong/duplicate ID, bad length, CRC/status error, missing/truncated reply, noise
overflow or deadline expiry rejects the complete transaction. Partial feedback
never escapes. Errors include request address/length, known ID where available,
and preserve I/O error kinds. No policy auto-restart is added.

Unix PTY tests cover a deadline spanning multiple replies, timeout restoration,
corruption, queued valid residual input drained before the next request, and
successful next-transaction recovery. Byte-stream tests cover fragmentation,
noise, missing replies, ordering, duplicate/unexpected IDs, invalid size/ID sets,
CRC and servo status failures. Run `cargo test -p rustypot` on Linux; Windows
does not run the two Unix PTY tests. Missing upstream example targets were removed
from the vendored manifest because the vendored source subset has no examples.

Wire limitation: v1 carries no transaction nonce. A valid same-ID stale frame
arriving *after* the input clear and during the next transaction cannot be proven
old by this decoder. The test proves queued-residual draining, not impossible
cross-transaction identification. Hardware static observation remains mandatory;
this is not a claim that noise, power or knee tracking problems are fixed.
