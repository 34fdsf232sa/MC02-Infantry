# MC02 Round 1.3 | First-flash clearance

**Software decision — READY to flash `MC02_p2_stand6_safe.elf` from `37c42ba6037af8ac116eb9d3469f79eb5fd91920`.** Both Round 1.2 blockers are closed in the synced source. This decision covers the selected image only. Hardware remains unflashed. Powered testing requires separate enclosure, independent cut and telemetry checks.

**Expected p2 SHA-256**  
`28a47811cb3b768b6a6cb2b4b9fe2a72e779131124f83b26e7d43c4af9dc8c47`

## Offline regression evidence

Temporary GCC C++20 tests used the synced gate, controllers, scheduler, codecs and extracted app methods with mock feedback, locks, send sinks and a deterministic actor. App lines 721–741 record the enabled destination before reading the baseline. Lines 1103–1127 and 1326–1362 enforce subsequent valid feedback on the expected bus. The gate in `code/drivers/chassis_safety_gate.hpp:312–376` requires enabled, baseline-valid and confirmed masks all equal to 0x0F.

| Test | Result |
|---|---|
| Missing post-enqueue baseline or wrong baseline bus, each hip separately | PASS. Immediate fault 2, timed disarm, disable requests, zero active submissions and no TX failure increment. |
| Count advanced at mock enable send entry, then frozen | PASS. The advanced count became the baseline. Neither one affected hip nor all four could start control. A later valid same-bus increment allowed control. |
| Wrong-bus feedback before confirmation, after confirmation and after first control | PASS on each hip. Wrong-bus samples could not qualify or sustain confirmation. Fault 2 blocked the affected control tick. |
| Invalid state, stale age, invalid bus, reset, re-enable and 32-bit counter wrap | PASS. Invalid samples cleared confirmation. A valid new count after re-enable, including wrap to zero, qualified. |
| Prior failure suite and healthy p2 | PASS. All 15 frozen-counter subsets, 12 individual query failures, persistent rejection, missing wheel routes, TX failures and split-bus stop behaved as expected. Healthy single-bus p2 issued four enables and 12 queries before first control at 32 ms. It reached Active with zero faults across 3,000 simulated ticks. Split-bus startup also passed. |

## Identity and physical release

All six distinct SHA-256 strings in `tuning/CURRENT_PARAMS.json` are 64 lowercase hex characters and match the dispatch by image, including corrected p3. Debug and Release flash sizes match 855252 and 803352 B. The coordinator reports 104/104 host tests. The full suite and ELF binaries were unavailable for independent rerun or hashing. Match the actual deployment file to the p2 digest above.

Boot index 2 selects `stand6_safe`, Route 1 headless, pure torque, 6 s, scale 1, hip/wheel limits 12.5/3.0 N·m and start/run up_z 0.940/0.800. Confirm disabled readback after deployment. The software check establishes RX progression relative to enqueue. It cannot establish drive receipt, physical stop time or balance stability.

**Hold powered runs until capture is live.** At 11:56:12 UTC on 2026-12-17 the Wi-Fi collector reported 1,531 bridge frames, zero CRC errors or sequence gaps, zero chassis frames and Wi-Fi inactive. The last bridge frame was at 11:53:09 UTC. WPM's last sample at 11:53:08 UTC showed 25.397 V, 0 A, output off and protection bypass false. Verify fresh, advancing Wi-Fi 0x82/0x84 and WPM records before motion. Keep BLE reserved for mobile and confirm the physical cut and enclosure independently.
