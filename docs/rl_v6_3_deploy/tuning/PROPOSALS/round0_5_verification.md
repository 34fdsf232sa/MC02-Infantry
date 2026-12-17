# MC02 Round 0.5 verification | 0 N headless chassis

**Pre-flash code blockers cleared? No. Hold release of the reviewed image.** The controller changes passed the focused host checks. The application can still accept held L1 after Bluetooth loss, commit a timed start after stop, and issue hip enable requests before validating the new guards. These affect both routes. The stop path also needs its retry scope and failure handling corrected. No parameter change resolves these paths.

The coordinator identifies the snapshot as `2e102a8`. `tuning/CURRENT_PARAMS.json` labels it `round_0_5_safety_hardened` without a commit hash. This review covers the supplied files. No hardware interaction, firmware change, flash or live capture took place. Operator confirmation of gantry safety and an independent power cut remains pending. The status file dated 2026-12-17 09:33:01 UTC and the parameter snapshot both report unflashed firmware.

## What passed

| Round 0 item | Verified result | Remaining qualification |
|---|---|---|
| 1. Measured guards and finite data | Both headless presets enforce abs(q) < 0.80 and −1.16 < front−rear < 1.06 rad. Non-finite gyro or up faults with 4, hip angle/rate or wheel rate with 5, callback failure or non-finite action with 6. Enabled controller faults return zero commands. | App warmup bypasses these checks. Target clamps remain ±0.80 and [−1.20,1.10], so a legal target may approach or exceed a measured trip. Keep the tighter measured guard. |
| 2. Torque and readback | App default is `kPureTorque`. Signed capped torque goes to MIT with zero kp/kd. All eight tune bounds match JSON, including 18.0 and 4.1633 N·m. All 49 listed dump keys match the source in order. Both displays include the new guards. | `rl mit imp` and remote 0x09 with bit 1 clear still select motor-side PD, outside the computed total torque cap. Require `tau` readback and exclude impedance from these trials. Neither display exports `run_min_up_z` (0.50). Dump omits kp/kd. Mode changes restore preset limits while preserving scale. |
| 3. Stop and restart | Initial stop attempts wheel zero and all known hip disables in one invocation. Pending flags are atomic. Stop before the pending operation is claimed cancels it. A UART timeout followed directly by a held-L1 connected frame stays blocked. | See A–D below. The snapshot's “<2 ms” assertion has no timing or delivery proof. |
| 4. Time and mutation gates | `ElapsedMs(10,12)=0` and `ElapsedMs(1,0xfffffffe)=3` in the host check. CLI scale and remote 0x0A/0x0B reject an already armed state. The reviewed setters check lock acquisition before committing. | The armed test precedes the lock. Concurrent commands can invalidate it. Signed elapsed time also returns zero at age 2³¹ ms (~24.86 days). Limit future-skew forgiveness and invalidate stale slots. The separate DS5 receiver still uses unsigned subtraction. |
| 5. Route 2 predictor and history | At 20 ms each way, nominal 5 ms yields eight pending slots. After filling, the alternating 4/6 ms durations total 40 ms. The newest LQR slot matches all six limited, scaled outputs. The 50 Hz history inverts those outputs throughout stand and blend and seeds the first Active input correctly. | The source records the controller request before CAN scheduling, quantization and delivery. This cannot establish actual motor torque or loaded crossover stability. Keep delay at 0 s pending measured transport and replay. |

Source anchors in `code/control/rl_chassis_controller.cpp` are lines 35–48, 86–88, 326–370, 414–442 and 770–893. See also `code/control/lqr_standup_controller.cpp` lines 229–240, 284–290, 399–435 and 563–569. App references below use `code/app/chassis_balance_app.cpp`. Default MIT selection is in the matching header at line 195. Torque dispatch is at 657–683, remote selection at 1429–1461, CLI mode at 1904–1936 and readbacks at 1942–2127.

## Required changes and regression tests

### A. A disconnected controller can count as a release

`code/drivers/ds5_remote/mc02_receiver.hpp:77–89` sets `online` from UART freshness. A fresh bridge packet with Bluetooth disconnected has `online=true`, `bt_connected=false`, `enabled=false`. App lines 858–868 treat this as a release. The following in-memory receiver test used valid synthetic frames and the extracted app branch with the release latch initially set.

| Time ms | Input | Release required after branch | Enable permitted |
|---:|---|---:|---:|
| 0 | Connected, L1 held | 1 | 0 |
| 81 | UART timeout | 1 | 0 |
| 90 | Reconnected, L1 held | 1 | 0 |
| 100 | Fresh UART, Bluetooth absent | 0 | 0 |
| 110 | Connected, L1 still held | 0 | **1** |

No connected release occurred. This demonstrates permission at the app gate. Actual output still depends on warmup and sensor state. A disabled command also resets controller fault state (controller lines 417–423), so the fault indication can disappear during cleanup before a physical release.

**Fix and retest.** Set or keep the latch on either link loss. Clear it only on a fresh, connected L1-up sample after the relevant arm, loss or fault, then require a subsequent press. Retain the fault reason for diagnostics. Test held L1 through arm, fault, Bluetooth loss with UART continuing, UART loss and reconnect, including stale pre-arm samples. Expect no 0xFC until a genuine release and new press.

### B. Stop can lose to an in-flight start or configuration change

`PollAsyncAck` takes ownership by exchanging the pending flag to false at 1221. There is no cancellation check between acquiring the mutex at 1242 and setting bench override and armed at 1250–1251. `DisarmAndStop` at 1018–1031 cannot cancel work already claimed by that exchange.

**Reproduced interleaving.** With simulated fresh sensors and mask 0x3F, stop before polling prevented the start. In a second run the harness completed stop immediately before the pending run acquired the mutex. The resumed handler returned with **armed=1, bench_override_active=1, disarm_cleanup_req=0**. Bench mode enables independently of DS5 (849–857). This is a deterministic ordering test, without an RTOS timing assumption. CLI timed start also sleeps 24 ms before committing at 2397–2402, leaving a window for remote stop. CLI arm has the same preparation gap at 2479–2489.

Related paths include pending zero at 1171–1213, CLI tune at 1974/2029, CLI scale at 2210/2219 and remote setters at 1499–1540. Checking armed before a wait cannot prevent a different writer arming before the update. Remote 0x0C arm at 1549–1569 also lacks the CLI's already-armed rejection.

**Fix and retest.** Serialize state transitions at commit. Invalidate in-flight requests with a stop generation or a single control-task owner. Capture the generation before preparation and reject any changed generation, active stop or conflicting state under the lock. Recheck disarmed status inside the same critical section as mutations. Ensure a stop arriving during commit wins, including lock timeout. Recheck stop before active dispatch. Test both CLI/remote directions with stop before claim, during the wait, just before commit and during dispatch. Require no old start, calibration or setter to survive stop or cross arm. Reject duplicate arm. A new explicit start must be distinguishable from old queued work.

### C. Hardware enable precedes measured safety validation

App lines 941–963 check online flags and start up_z only. During the 16-tick warmup, the controller receives a disabled command and returns before `CheckSafety`. With level posture, fresh inputs and LF exactly +0.80 rad, the extracted branch requested **four paced enables** before the first enabled controller step produced fault 5. No nonzero control output was observed in this test. There is also no full safety recheck during those 32 ms.

**Fix and retest.** Share the controller's strict startup predicate with the app before the first 0xFC and every warmup tick. On any invalid sample stop issuing enables, disable already enabled drives, latch the reason and require a new release. Inject exact guard boundaries, NaN/Inf, stale feedback, motor fault and tilt both before and midway through warmup. Require zero enable requests when initially invalid and no further enable after loss.

### D. Stop retries expand the known mask and send failures go unchecked

The initial known-hip loop at 598–616 is correct for partial discovery. Lines 618–620 can select all hips after hardware enable. Line 651 always restores 0x0F on pass two. `PickScheduledHipMask` at 527–547 resolves unknown hips to a fallback bus. With only ID 5 known and hardware initially disabled, the mock recorded initial ID **5**, followed by retry IDs **5, 3, 4, 2, 5**. This sent unknown IDs to the known fallback bus. It did not demonstrate broadcasting across all physical buses.

`SendStdFrame` returns enqueue success at 76. Wheel zero and hip disable calls ignore that result and advance masks anyway. The immediate stop can be followed by another paced send on the same tick (913–914, 974–975). Stop may wait up to 30 ms for the mutex, with deferred cleanup on failure. CLI and remote can signal success before delivery. A software flag or enqueue attempt cannot certify a 2 ms physical stop.

**Fix and retest.** Preserve the known and previously enabled ID-to-bus mapping across both retries. Never guess missing routes. Track enqueue errors, retain failed destinations for bounded retries, latch incomplete stop and inhibit re-arm. Distinguish stop requested from confirmed. Exercise empty, partial, full and split-bus maps, queue full and lock contention with mocks. Check no fallback to unverified IDs, no active frames after stop and visible failure on missed delivery. Later, independently measure detection, enqueue, wire receipt and six current decay times on the protected rig.

## Verification scope and next decision

- Compiled temporary C++20 host tests with GCC at −O2 against the synced controllers. Across both headless routes, **180 fault cases** passed (48 exact/outside joint and pair boundaries, 96 non-finite sensor cases, 36 non-finite callback cases), plus **24 interior cases**. All tested faults returned zero hip and wheel torque. Synthetic level XML posture, deterministic ±1 actions, scale 0.10 and caps 5/0.5 N·m produced at most 0.50/0.05 N·m. Five 29D frames retained [0,1,0,0] at offsets 19–22. Route 1 reached Active at 1400 ms. Route 2 first inferred at 1460 ms and reached Active at 1660 ms with both 0 and 20 ms predictor settings, excluding warmup. No physical delay or plant was simulated.
- Separate in-memory harnesses compiled the relevant app branches with the supplied receiver, scheduler and controller, using stand-ins for locks, feedback, time and output sinks. They tested logic and ordering only. No target HAL, real bus, hardware or actor weights were used. Parsed the tune ranges and dump field names against JSON. Temporary binaries were removed.
- The supplied snapshot reports 93/93 host tests, Debug 837332 B flash / 116424 B DTCMRAM and Release 789256 B / 116416 B. These match the coordinator's numbers. The complete test suite, build outputs and deployed actor identity cannot be independently verified here. SHA-256 prefixes for app, RL controller, LQR controller and parameter JSON respectively are `659468152a75f813`, `f2458bb0aad58f56`, `0b59f30ab08a9cc6` and `8ae8c20b13a4e88f`.

**Next decision.** Return a revised snapshot and passing A–D regressions for code clearance. Keep the physical release separate. After operator confirmation and approved deployment, begin with inhibited passive `rl status`, `rl ping`, `rl diag 10`, `rl tune`, `rl mit` and `rl dump` captures. Expect headless Route 1, pure torque, disabled state and the revised guard values. These commands cannot refresh silent hips. Do not arm or run from this report. The Round 0 plan's old guard, MIT default, CLI ceilings, stop, latch and predictor descriptions are superseded by this review. Its independent stop, six-motor freshness and loaded crossover evidence requirements remain open.
