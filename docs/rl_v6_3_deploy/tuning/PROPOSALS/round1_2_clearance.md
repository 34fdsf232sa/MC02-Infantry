# MC02 Round 1.2 | Pre-flash review of 21a2581

**HOLD software clearance for the selected p2 image.** All requested nominal regression cases passed. Two additional host tests allowed first torque without a new LF sample after enable. Owner confirmation of the enclosure and independent cut is recorded. The remaining issue is in software. No hardware was accessed or flashed.

## Retest results

Temporary GCC C++20 harnesses ran the synced controller, scheduler, feedback gate and extracted app methods, including the control-loop sensor and warmup branches. Mock feedback, locks, frame sinks and a deterministic actor replaced the physical system. Fault runs below ended the timed override, disarmed and produced zero controller commands with no active submissions.

| Injection or control | Observed result |
|---|---|
| Reject each of 12 successive single-bus warmup query positions in separate runs, then reject every query | All 13 passed. Fault 8 and active_tx_fails +1. Persistent failure aborted at the first query. |
| Freeze any nonempty subset of four hip counters with readable baselines | All 15 subsets blocked first torque with fault 2 and no TX failure increment. Stale feedback and state 8 also aborted. |
| Lose either wheel route on the warmup lookup after valid state collection | Fault 3 and no TX failure increment. Direct missing-second-route test issued no partial wheel zero. Null bus or rejected wheel enqueue gave fault 8 and +1. |
| Stop between split-bus hip queries | No second query, no active submission and no spurious TX failure. |
| Healthy p2 | Four enables and 12 queries in 16 ticks. First control at 32 ms. Across 3,000 simulated ticks including warmup, 2,984 hip control submissions, Active reached, no fault or TX failures. Split-bus startup also passed. |
| Telemetry contention | TryCopyTelemetry returned false with output unchanged at 50 and 20 ms and copied on success. CmdDiag and CmdRunTimed skip failed reads at app lines 2418 and 3214. |

## Remaining first-torque issue

In `code/app/chassis_balance_app.cpp:718–735`, the baseline read precedes enable enqueue and its success is optional. `code/drivers/chassis_safety_gate.hpp:320–348` substitutes zero on read failure and accepts any subsequent valid count unequal to that baseline. A sample up to 120 ms old can pass the 32 ms warmup.

With LF frozen after enable and the other three hips updating, a readable baseline of 1 correctly gave fault 2. Two separate injections instead produced **confirmed mask 0x0F, fault 0 and a first active submission**.

- Return false only on LF's pre-enable baseline read, then expose the same cached count 1.
- Advance LF from 1 to 2 at mock send entry, before enqueue acceptance, then deliver no further LF feedback.

The synthetic LF controller demand was +5.00 N·m. This demonstrates a software ordering gap. It does not establish physical motion or occurrence frequency.

**Correction verified in memory only.** After recording the successful enable destination for stop cleanup, capture a valid same-bus count after enqueue and require another valid matching-bus sample before first torque. Fail closed on unavailable baseline or bus mismatch, classifying unavailable feedback separately from TX failure. A host-only trial using a second baseline read after enqueue blocked both reproductions with fault 2 and preserved the original passing cases. Retest failed second reads and changed routes in the actual revision. Enqueue success alone cannot prove drive receipt.

## Image and capture checks

- The snapshot selects `MC02_p2_stand6_safe.elf`, boot index 2, RL_UNIFIED_HEADLESS, pure torque, 6 s, scale 1, caps 12.5/3.0 N·m and start/run up_z 0.940/0.800. Its manifest SHA-256 matches the dispatch, `fcc570933ff9fe6a34a8148b189ebcbe3cb4d209a953792dd29550f2d6ae16e9`.
- Five of six supplied hash strings match. The unrelated p3 manifest has 63 characters, missing the 3 in the dispatch fragment `…b752d36a…`. Recheck p3 against the ELF before using it. The reported 104/104 suite and ELF contents were unavailable for independent reproduction.
- The NUC status showed PID 2217564 listening on Wi-Fi only with BLE disabled and zero 0x82 frames at 11:35:46 UTC. Reserve BLE for the phone. The WPM snapshot at 11:34:07 UTC showed 25.426 V, 0 A, output off and protection bypass false. Those are idle readings. Live capture, drive response and stop timing remain unverified.
