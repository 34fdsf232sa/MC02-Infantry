# MC02 Round 1.1 | Offline clearance for cf2bbfd

**HOLD. Owner area and independent cut sign-off alone are insufficient.** The earlier five reproductions now pass, but criterion 2 remains open. With p2 and no new hip feedback after enable, the app proceeded to a nonzero command even when every warmup hip query failed. No hardware was touched.

| Criterion | Offline result |
|---|---|
| 1. Stop precedence | **Pass for tested interleavings.** Stops before the lock, during the motor-mask read and on either side of the armed store left no timed override or armed state after cleanup. Deferred cleanup reasserted disarm. A stop after the first mock enqueue suppressed the next send in split-bus enable, wheel zero and active dispatch. These checks do not prove physical stop latency. |
| 2. Enable and active TX | **Partial.** All eight single-bus wheel-zero/enable submission positions through the first four ticks, missing routes, incomplete masks and rejected active hip/wheel commands produced fault 8, zero controller output and timed disarm. The subsequent zero-gain hip query path bypasses this handling. |
| 3. Persistent stop destinations | **Pass.** After 16 failed retry ticks, a second stop without feedback retried both original routes. Changed feedback added destinations while preserving prior obligations. Configuration stayed blocked through retries and unlocked after successful submissions. This verifies enqueue results only. |
| 4. Tilt selection | **Pass.** All six profiles rejected up_z 0.0001 below the start threshold before enable, during warmup and SoftStart. Active accepted its run threshold and rejected 0.0001 below it. |
| 5. Configuration and diagnostics | **Pass for run configuration and dump.** Checked all five preparation paths. Tested CLI preparation exclusion, pending flags, stale-version rejection and profile reset to custom/6 s. All five manual setter families clear the profile. The 59 successful dump keys match JSON in order. Lock failure returns the busy error. Separate caveat below. |

## Remaining release issue and retest

In `code/app/chassis_balance_app.cpp:588–649`, `StepPacedHipPing` discards the enqueue result at line 644 and returns the selected mask. Warmup ignores that return at 1255. The final gate at 1267 checks enable submissions only. The age test at 1027 permits a pre-enable sample for 120 ms, longer than the 32 ms warmup.

**Regression evidence.** One simulated bus, level XML posture, p2, four accepted enables, fixed hip RX counts of 1 and sample age 32 ms at first control. With 0, 1 or 12 rejected warmup queries, all three cases reached a nonzero mock hip submission with LF controller demand +5.00 N·m, fault 0 and active_tx_fails 0. The magnitude comes from a stub actor. Also, `SendZeroWheelCurrents(false)` at 735–775 returned success when just one of two wheel routes remained readable on the second lookup.

**Required retest.** Propagate warmup enqueue failures to the existing fault-8 abort and count them. Require both wheel routes and fresh, valid feedback from each hip after its enable before first torque. Repeat with one/all query failures, successful sends but frozen RX counts, one missing wheel route and a healthy control case. Failed cases must disable with no active command. Distinguish absent feedback from TX failure.

**Diagnostic caveat.** `rl diag` still uses a 20 ms `CopyTelemetry` fallback to default data on contention (1324–1331, 2327). Use a successful `rl dump` for clearance evidence. After manual overrides the default is 6 s, so an intended 8 s comparison needs explicit duration.

**Scope.** Temporary C++20 host harnesses used the synced controller, receiver types, gates and extracted app methods with mocked scheduling, feedback and send sinks. The six manifest hashes and Debug/Release flash sizes match the dispatch. The 103/103 suite and ELF contents were not independently reproduced. The snapshot reports unflashed firmware. PID 2201622 showed zero 0x82 frames at 11:17:21 UTC, so live fault decoding and link readiness remain unverified. Retain the owner's separate area, landing and independent power-cut checks.
