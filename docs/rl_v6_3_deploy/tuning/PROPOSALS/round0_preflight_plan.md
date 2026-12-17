# MC02 Round 0 | 0 N springless chassis preflight

**HOLD powered enable and ground contact.** This is an offline review for the coordinator and qualified rig operator. No hardware commands were issued. The only live file, `telemetry/live/HARDWARE_STATUS.json` at 2026-12-17 09:33:01 UTC, reports v6.3 unflashed, no STM32 CDC, no live stream, bridge bt=0 and a UDP timeout. Probe enumeration establishes no controller identity. `tuning/CURRENT_PARAMS.json` agrees on flash status. Treat its values as candidate defaults until build, actor and runtime readback agree.

**Next evidence requested** — refreshed status, build and headless actor identity, disabled serial transcript and synchronized passive capture (§2, §5). Resolve silent hip discovery under independent inhibit. No powered L1, timed run or load transfer on the present evidence. All new thresholds below are conservative screening proposals for this rig, pending coordinator validation. A failed gate ends the trial. Keep the gantry able to catch the full chassis even when power disappears.

## 1. Controller and evidence audit

Sources are relative to this sandbox. Use `docs/standup_mode_config.json` **headless_chassis_only** for references and tables. Its top-level reference values and LQR tables describe a different mass. The selector there is `lqr_headless`, whereas the app constructor, controller and parameter snapshot default to Route 1. CLI spelling is `rl_headless`, distinct from JSON `rl_unified_headless`.

| Check | Result and implication |
|---|---|
| Mechanical model | `docs/v6_headless_run.json` gives 0 N, 14.069518 kg and scene hash prefix 281276f1eac69aa8 matching the LQR report. C++ uses M=14.0695183231, pendulum m=13.5183183231 kg, Mg/4=34.50549 N, cx/cz offsets 0.014113/0.041200 m, R=0.075 m. Offline pitch inertia 0.23121797 kg·m². |
| Numeric comparison | Parsed C++ `kGainsHeadless` and `kFkHeadless` against Python `K_HEADLESS` and `FK_HEADLESS` and JSON ascending rows. All 16 gain and 35 FK entries match exactly, with double Horner evaluation and L clamped to 0.16–0.45 m. The stand path uses these fits, not the separate five-bar utility. LQR header actor and FF arrays also match exactly. |
| Hip references in LF, LR, RF, RR order | XML `nom_hips` = [0.425, −0.225, 0.425, −0.225] rad for calibration, FK and readiness. RL preset `actor_nom_hips` = [0.42644856, −0.23181598, 0.42646477, −0.23071284] rad. `hip_ff` = headless `chassis_ff` = [6.9073735, −7.8605433, 7.0624533, −8.0571839] N·m. Matches to printed precision including rounded training FF. Height multiplier clip(1−2.4 dz, 0.70, 1.30). Actor span 0.35 rad and PD 80/2.6. |
| Observation and inference | Both headless routes use 5 oldest-first float32 frames × 29 = 145. The 125D named constants apply only to legacy here. Protocol bit 7's 125D comment is stale. Each frame has gyro×0.25 [0–2], body up [3–5], vx/0.5wz/10dz [6–8], q−actor reference [9–12], hip rates×0.12 [13–16], wheel rates×0.05 [17–18], **[0,1,0,0] [19–22]**, previous six actions [23–28]. No wheel position. Input clip ±20, W8A16 normalization clip ±10, tanh once, actions ±1. `rl_policy_runner.cpp` selects `kW8A16StandFlatV6Headless`. Init sets a flag. Weights and binary provenance are unavailable here. |
| Torque envelope | At speed w the model factor is max(0,1−abs(w)/w0). Hip 26×0.96=24.96 N·m at zero, w0=23.0383 rad/s, LQR stand/blend soft ceiling 23.8. Wheel command 4.2, envelope 0.31×15.8×0.85=4.1633 N·m, w0=61.35. MIT field ±18 N·m, kp/kd fields 500/5. C620 ±16384 counts maps to ±20 A at 4.1633 N·m. Keep hardware ceilings ≤18/4.1633 despite larger CLI or SOP numbers. No independent wheel overspeed trip visible here. |
| Limits | RL targets clip ±0.80 rad and preserve pair midpoint when clamping front−rear to [−1.20,1.10]. The crouch path adds individual target clipping to the reference example. These are target limits. `CheckSafety` faults measured abs(q)>1.35 or pair outside [−1.55,1.45]. **Measured inner guard (−1.16,1.06) and calibrated ±0.80 range are missing as trips.** No exposed guard key. Require an independently verified fast interlock or corrected firmware before torque. |
| Timing and stop | Nominal tick 2 ms, actor every tenth tick. One hip per bus per tick means 8 ms per hip on one bus, 4 ms on two evenly split buses. Controller output and motor delivery can differ. App can skip a tick on mutex failure. SPI waits can exceed a tick. Send return values are not enforced by the scheduler. No demonstrated 2 ms physical cut or hard inference deadline. See §2. |

**Verification scope.** `docs/headless_onnx_verification.json` recommends best update 675, 13/13 Route 1 cases, minimum up_z 0.98271, best PyTorch/ORT maximum difference 4.77e−7. Final update 847 passed 6/13. The separate snapshot reports W8A16/ONNX 0.00760 and 89/89 host tests. Neither was independently reproduced. Require best-weight hash and target parity record. Training used 20 ms policy steps, one step each observation/action delay and jitter 1, ±0.02 rad zero randomization, mass/CoM randomization 1.6 kg/0.038 m. These do not qualify this rig, derating or its latency.

| Recount of `docs/lqr_headless_verification.json` | Stand passes | Recorded handoffs | By 2.5 s | By 4 s | Max hip / wheel N·m |
|---|---:|---:|---:|---:|---:|
| A, all cases | 44/44 | 44 | 36 | 42 | 14.362 / 3.975 |
| A subset, 200 Hz, zero delay | 15/15 | 15 | 15 | 15 | 10.618 / 3.081 |
| B, noisy CoM sweep, 50 Hz, 20 ms each way | 11/11 | 5 | 0 | 5 | 12.130 / 3.310 |

A reaches 5.14 s. One 50 Hz delayed A record reports −12.37 mm stagger at handoff, beyond the 9 mm estimated gate but inside the 15 mm test tolerance. Reconcile measurement definition before treating it as gate evidence. The separate ONNX crossover passed **1/3**, centered at 5.18 s, with no handoff at ±15 mm x offset. None meets the current 4 s deadline. Keep Route 2 experimental. Avoid extending the timer to force success.

**Offline checks performed.** Compiled the snapshot controllers and MIT codec in a temporary host harness. Fixed level XML posture, fresh flags, deterministic [+1,−1,+1,−1,+1,−1] action vector, scale 0.10, hip/wheel limits 5/0.5, start 0.985, timeout 2.5. Checked all five auxiliary slices at every inference and bounded output ≤0.50/0.05 N·m. Route 1 first actor/Active at 0/1400 ms, Route 2 first actor and blend/Active at 1460/1660 ms, excluding app warmup. Both accepted measured pair +1.10, faulted at +1.46 and latched until disable. Start up_z 0.98 faulted. With LF displaced +0.10 rad, only Route 2 faulted at 2502 ms. These are controller checks with synthetic states and callback, without plant, CAN delivery or actual policy.

## 2. Release checklist before wheel contact

1. **Power off.** Verify bare 0 N build, pack location, actual mass and CoM against model, link fasteners, pivots, symmetric travel, clearance and encoder fixture. Record deviations. Hold for review at ≥2 kg or ≥15 mm per SOP, and review smaller x shifts for Route 2. Suspend fully, restrain legs safely without driving into stops, guard wheels, clear the sweep area. Assign a separate operator to a tested independent actuator power cut. Verify drive disable, regen protection, supply voltage/current and thermal trip settings against actual approved equipment limits. Missing limits block torque.
2. **Bus topology.** With power removed record CANH–CANL resistance per populated segment and compare with the actual termination design (two 120 Ω in parallel give 60 Ω). Confirm harness, ground, IDs, channel assignment and no duplicate writers. Check host evidence of Classic CAN 1 Mbps, 80% sample, standard 8-byte frames and valid termination/ACK on every possible TX bus. Complete the BUS table below.
3. **Passive capture only.** With drive energy independently inhibited, controller stationary and boot calibration complete, verify build first. Once identified, operator may collect these reads individually. No pending calibration, run, remote command or disable sequence. This block requests no CAN TX.
   
   ```text
   rl status
   rl ping
   rl diag 10
   rl dump
   rl mode
   rl mit
   rl tune
   ```

   Require armed=0, hw_en=0, DISABLED/NONE, command disabled, zero outputs, headless init=1, no inference failures, settled 500 Hz and fresh IMU. `rl diag` defaults to 5 s, clamps 1–30 s, prints about every 80 ms. `rl ping` aliases status. Remote 0x02 ACK uses cached age only. No read solicits a silent joint. Missing, old or heartbeat-only data are **unverified**. Do not infer tilt, zero or online state from placeholder zeros.
4. **IMU.** BMI088 IDs 0x1E/0x0F, default map XYZ +++ (axis code 0). Over 5 s level require up_z≥0.998, abs(up_x,y)≤0.05 each, gyro means within ±0.03 rad/s, acceleration magnitude 9.81±0.5 m/s². +X forward, +Y left, +Z up. Under inhibit tip nose down about 5° → pitch and moving gyro_y positive, up_x≈−0.087. Nose up reverses. Left side down → roll, moving gyro_x and up_y negative. CCW from above → positive yaw change and gyro_z. Return level each time. If bias fails, review mounting then stationary disarmed `rl cal` and repeat. Never calibrate through a sign error.
5. **Genuine joint feedback.** Verify passive data first. If hips only heartbeat, require the host's independently inhibited, paced feedback check. If standby is used, first establish known safe buses, independent inhibit with feedback retained, no pending run, verified zero profile Z (§3), DS5 L1 physically released and neutral controls. Only then use `rl arm` with **no L1** for standby, capture externally, then `rl stop` and confirm disabled. Both commands transmit. Arm checks IMU, requests paced discovery and waits 24 ms, without requiring all six online. Standby polls one hip/bus per 8 ms and sends wheel zeros at 50 Hz. Require 60 s continuous 0x3F after acquisition with all four hips and both wheels together. No safe inhibited feedback path → hold. Never use a timed run to discover motors.
6. **Signs and zero.** With independent inhibit confirmed, commands blocked and mechanism supported, check one small permitted joint movement at a time with fresh samples and mechanical reference. Model q=sign×(p_mot−offset), dq=sign×velocity. No extra wrap or offset. Verify +Y right-hand rotation increases each model coordinate, reverse restores it. At XML fixture require each q within 0.02 rad of nominal and both pair differences near +0.650 (±0.04 rad).

   | Joint | ID | sign | offset rad | Expected fixture p_mot rad |
   |---|---:|---:|---:|---:|
   | LF | 5 | −1 | 0.1679 | −0.2571 |
   | LR | 3 | −1 | −1.9874 | −1.7624 |
   | RF | 4 | +1 | −0.1683 | +0.2567 |
   | RR | 2 | +1 | 1.9870 | +1.7620 |

   Wheel L/R ESC 2/4, RX 0x202/0x204, signs +/−. Forward hand rotation gives raw RPM +/− and both model speeds positive, sign×RPM×2π/(60×15.8). Confirm output direction separately at first restrained pulse. Keep preset offsets. `rl zero nom` actively queries and rewrites offsets to current pose, so exclude from diagnosis.
7. **Fault proof before torque.** Use offline injection and inhibited rig traces, never live unplugging, deliberate powered falls or forced splits. Exercise both sides near −1.16/+1.06 and ±0.80, then beyond hard limits synthetically. Check L1 release, link loss (>80 ms), IMU age >20 ms, motor age >120 ms, hip state ≥8, wheel temperature >80°C, start/run tilt, callback failure, bad dimensions, NaN/Inf, overrun and power cut. Require fault or disable, immediate external stop on inner limits, no restart on reconnect, no stale command and explicit re-arm. W8A16 rejects nonfinite final actions, but some bad inputs and successful callback values are sanitized to zero. Hip temperature and missed deadlines have no equivalent explicit trip here. Require independent coverage.
8. **Measure stop latency.** Timestamp event, timeout detection, next controller zero, last CAN command, disable receipt and measured current decay on all six. Require SOP zero within one 2 ms cycle after detection or keep torque blocked pending independent protection. `StartPacedDisable` requests wheel zero, then two hip 0xFD passes (four ticks/pass on one bus, about 16 ms total scheduling budget, delivery unconfirmed). `hw_en=0` precedes completion. Link loss or release may leave armed true and regain enable on held L1. Require a tested restart inhibit. Test the physical cut independently of communications and repeat stop proof at lowest bounded output only after inhibited tests pass.

### Bus evidence and disposition

| ID | Finding and required check |
|---|---|
| BUS-01 | Historical ID5/LF disappeared even with clean counters. Verify every low nibble on shared 0x006, per-ID age and count, especially LF. Isolate with power-off topology changes from single to pairs, three, four and all six if needed. Raw ID mask 0x1C differs from telemetry bit order. |
| BUS-02 | Prior LEC=4, EP/EW, TX starvation. Require no new errors, loss or backlog, healthy termination and TX free recovery. Record TEC/REC/LEC, BO/EP/EW and FIFO. |
| BUS-03 | ISR now learns bus then filters signature bytes 1,2,3,7 before decoding. Confirm heartbeats never refresh age or produce 12.305 rad/74°C artifacts. |
| BUS-04 | Historical 12-frame burst replaced by per-bus scheduler. Verify actual spacing, replies and no loss on shared RX. |
| BUS-05 | Dec 14 BLE log has 10/10 ACKs, 22–53 ms, detail 0, transient 0x05 LF+RF for about 120 ms. Current passive reads cannot reproduce the old active query. Disarmed mask decay alone is inconclusive. |
| BUS-06 | Seen checks exist, but unsigned now−ms can wrap when ISR updates after time capture, especially across status sleeps. Correlate with timestamped RX, investigate huge ages or false dropouts before release. |
| BUS-07 | App sets DLC 8. H7 lower-layer conversion absent. Require wire confirmation. |
| BUS-08 | All unknown hips can broadcast to all configured buses on discovery. Stop also has fallback routing. Verify learned buses or exclude unconnected channels before TX. No probing open buses. |
| BUS-09 | Earlier UDP had two sequence breaks and 17/298 reports at 300 Hz. Require uninterrupted trace and independent tick timing. |
| BUS-10 | No FDCAN registers in 0x82. Obtain host-side ECR/PSR/IR, queue, lost-frame and TX-error evidence. |
| BUS-11 | No current power evidence. Log synchronized bus V/A/W including minima and regen peaks. Do not reuse historical voltage as an approved limit. |

Dec 3 bench evidence in `telemetry/baseline/` corroborates the wheel hazard. The 150333 chassis test aborted at W4 −9007 rotor rpm (59.70 rad/s magnitude at output), whereas 150612 completed with peaks 3438/3445 rpm. The 60 s CSV (256 rows) averaged +2999.86/−2999.78 rpm and +0.518/−0.664 A feedback from spin time 5 s onward. The sweep CSV (735 rows) includes reverse −3000.93/+2996.36 rpm over the same settled window. Both wheel logs show higher transient peaks than sampled CSV maxima. Combined sampled voltage 23.070–23.408 V, maximum recorded temperature 26°C. Speed-loop data cannot validate balance torque control.

## 3. Proposed settings and release bounds

**Use pure torque for capped diagnostics.** `chassis_balance_app.cpp:624–676` sends only signed `tau_hip` with zero gains in `tau`. In default `imp` it sends position, scaled gains and clipped FF. Motor-side PD adds torque outside the reported equivalent clamp. Route 2 forces pure torque through blend then follows the configured MIT mode. Neither the FF field nor telemetry proves the total impedance torque. Pure torque changes feedback bandwidth, so require delivery, stability and actual current evidence again at each load. Keep impedance blocked until a drive-side total cap and stop response are proven.

| CLI key → parameter | Snapshot → Z | Parser interval | Proposed progression or hold |
|---|---|---|---|
| scale → torque_scale | 1 → 0 | 0–1 | G1 0.10, G2 0.20, G3 0.30 maximum suspended. Scales both ends after clipping in pure torque. |
| hip_lim → hw_hip_torque_limit | 18 → 0 N·m | 0–26 | G1–G3 5.0, below 30% of 18. Later supported review ceilings 10, 14, 18. |
| whl_lim → hw_wheel_torque_limit | 4.1633 → 0 N·m | 0–4.2 | G1–G3 0.50, later supported ceilings 1, 2, 3.2, 4.1633. Limit unloaded acceleration independently. |
| start_up_z → start_min_up_z | 0.8660254 → 0.985 | 0.5–1 | Keep 0.985 (≈9.94°) through trials. Applies through SoftStart. Active uses fixed 0.50 (60°), requiring earlier external abort. |
| timeout → standup_timeout_s | 4 → 2.5 s | 0–30 | Match proposed integration deadline. Only Route 2 pre-blend, strict greater-than. Zero disables. Route 1 needs external progress monitoring. |
| lqr_delay → lqr_delay_s | 0 → 0 s | 0–0.020 | Hold zero for local baseline. No unmeasured compensation. See §4. |
| kp → hip_kp | 80 → 80 N·m/rad | 0–300 | Keep trained actor stiffness. |
| kd → hip_kd | 2.6 → 2.6 N·m·s/rad | 0–15 | Keep trained damping. MIT field maximum 5. Route 2 inversion and blend endpoint hard-code 80/2.6. |

**Z setup, disarmed only.** Run one line at a time after passive checks, with independent inhibit. For Route 2 substitute `rl mode lqr_headless` for the mode line. Mode or model selection installs defaults, retaining scale on mode selection. Repeat all settings after every switch or reset. Some setters can print success after lock failure. Stop on any readback difference.

```text
rl tune scale 0
rl mode rl_headless
rl mit tau
rl tune hip_lim 0
rl tune whl_lim 0
rl tune kp 80
rl tune kd 2.6
rl tune start_up_z 0.985
rl tune timeout 2.5
rl tune lqr_delay 0
rl mode
rl mit
rl tune
rl status
rl dump
```

**G1 changes from Z**, only after §2 release, disarmed under inhibit. Set scale last. Read back before enabling. A static measured level start can still generate wheel assist (−1.08 N·m before action, clamp and scale at t=0). Zero velocity command is not zero output.

```text
rl tune hip_lim 5
rl tune whl_lim 0.5
rl tune scale 0.10
rl tune
rl status
```

G1/G2/G3 per-actuator upper bounds are 0.50/0.05, 1.00/0.10 and 1.50/0.15 N·m hip/wheel before encoding. G1 wheel ≈197 counts or 0.24 A. MIT zero encodes as 2047 of 4095, nominal decoded −0.0044 N·m. Verify neutral physically. Z does not isolate power. Separate G2 and G3 changes are `rl tune scale 0.20` and `rl tune scale 0.30` with identical stops and readbacks. No automatic progression.

**Load planning after G, subject to new review.** Only on captured, load-measured support, propose the following ceilings for replay then review. Change one setting per disarmed trial with scale held at or below the row. Recheck after each change. Ramp scale by ≤0.10 per reviewed step. Increase support first if there is sag or clipping. Never use limited output to catch the chassis.

| Support review point | Example disarmed changes, separately | Maximum hip / wheel N·m |
|---|---|---:|
| Substantial external support | `rl tune hip_lim 10`, `rl tune whl_lim 1`, up to `rl tune scale 0.50` | 5 / 0.5 |
| Progressively loaded fixture | `rl tune hip_lim 14`, `rl tune whl_lim 2`, up to `rl tune scale 0.70` | 9.8 / 1.4 |
| Captured load assessment | `rl tune hip_lim 18`, `rl tune whl_lim 3.2`, up to `rl tune scale 0.90` | 16.2 / 2.88 |
| Absolute ceiling pending validation | `rl tune whl_lim 4.1633`, `rl tune scale 1.00` | 18 / 4.1633 |

At nominal posture the largest actor bias alone is 8.057 N·m. Reducing scale also reduces gravity support and effective gains. Even 0.90×3.2 is below the 200 Hz zero-delay Suite A wheel peak. These rows are **not standing guarantees**. Require measured support transfer, adequate residual authority and validated replay at the selected settings before relaxing the tether. Do not escalate to overcome a fault.

**Other controls.** Freeze offsets, `rl wheelmap 2 4 1 -1` and `rl imumap 0 1 2 1 1 1` at verified defaults (shown as setter syntax only). Wheel IDs must be distinct 1–4, axes a permutation of 0–2, signs ±1. Mapping changes invalidate checks. No CLI teleop-limit setter. Request host-side disarmed limits via approved 0x0B configuration, app [1.2,2.4,0.05] → [0,0,0] for static, then [0.05,0,0] or [0,0.10,0] for single-axis trials in m/s, rad/s, m. Protocol accepts maxima [2.5,5,0.06], headless actor clamps [±0.7,±1,±0.05]. Confirm actual commands. Exclude parallel writers, pending remote timed runs, `rl scale` and remote 0x0A/0x0B changes while armed. Those setters lack the `rl tune` lockout. No exposed tune key for measured guard, assist, VMC, ramp, blend or run tilt.

## 4. Operator sequence after evidence release

**Common trial cycle.** Begin disabled, with the selected profile verified and DS5 connected, neutral, L1 released. Use `rl arm` only with independent stop operator ready. Verify standby, fresh 0x3F, correct scale, no fault and hw_en=0 before deliberate L1. A held L1 can enable without a new button edge. Block other command sources before arming. CLI stop does not explicitly cancel a pending remote timed start in this snapshot. It checks freshness and start up_z before paced 0xFC and 16 ticks (32 ms) of warmup. Full joint checks occur later. At end release L1, execute `rl stop`, verify physical zero and disabled state, then `rl status`, `rl dump`, `rl tune`. On hazard use independent cut immediately, release L1 and stop, retain pre-fault trace before reset if available. Restore Z disarmed, investigate, repeat the failed gate. Do not rely on an ACK or a single console.

**Timed alternative for syntax verification only.** `rl run 1 0 0 0` is a separate disarmed start, integer 1–30 seconds with optional vx, wz, dz in that order. It requests paced CAN preparation, waits 24 ms, checks ages and directly enables bench override **without DS5 deadman**. It blocks that CLI, drains buffered input, polls new keys about every 20 ms, prints about every 200 ms and calls stop on return. Never queue commands behind it or precede with arm. Keep timed runs excluded from Round 1 powered tests. One second cannot cover either nominal transition. Remote 0x0D has distinct timing and pending-start semantics.

1. **Suspended, Route 1 first.** Use Z for inhibited state and watchdog exercises. Then G1 on restrained links, with a verified independent duration cutoff ≤0.20 s from first active output, wheel clearance and external speed trip. Check sign, current, saturation, stops and temperatures. Only after three clean repeats consider G2 then G3. End early for sustained clipping. A low cap may make this likely, especially for LQR gravity support. Hold for trace review instead of increasing the cap on that result. Do not demand a free-air stand. Repeat from Z for Route 2 only after its replay checks. No hot route switching.
2. **Supported then light tether, zero command.** First ground contact only after all suspended gates and supported replay. Start near verified nominal, no deep crouch. Transfer weight incrementally using the approved §3 profile. Keep full fall arrest and monitor tether load. On Route 1 test through 1.4 s and at least 3 s Active. Require three clean repeats before reducing support. Test Route 2 separately under support only if its history, gate and blend have been verified. A missed gate ends the trial, never switch live to recover.
3. **Static ground balance.** With slack catch still fitted, require three 10 s Active zero-command windows, no tether catch, faults, dropouts or clipping, absolute roll and pitch <5° each, RMS each <2°, final 5 s mean signed forward wheel proxy abs(0.075×mean(dqL+dqR)/2)<0.03 m/s, corroborated by external displacement <0.15 m over those 5 s. Compare matched posture, load and settings across routes. Retain only a route passing its own transition checks.
4. **Later low speed.** After stable Active, use a verified limited DS5 input, ramp over ≥0.5 s to +0.05 m/s for 1 s, return to zero for ≥2 s, repeat separately in reverse, then ±0.10 rad/s yaw separately. Keep dz=0. Require correct direction, no increasing oscillation or slip and return to static criteria. No untethered work proposed.

### Transition checks and transport

- **Route 1** — `StepRlUnified` repeats the first frame five times with zero prior action, smoothstep 0.90 s, damping factor 0.24+0.76s³ and FF 0.35+0.65s for smooth progress s. Lift cap 5→19 over first 0.162 s, released above s=0.90 subject to model/hardware caps. Commands held zero to 1.20 s, assist fades through 1.40 s. Code uses 18, 0.55 and 0.03×sum of wheel rates, equivalent to 0.06×mean. JSON's third gain needs the mean convention. Preserve history. Active is time-based with no separate upright dwell. Require upright criteria externally by 1.40 s and Active by 1.45 s from controller start on loaded trials.
- **Route 2** — stand gains hip 20/0.85, fold 25/2, sync 24/0.5, roll 3/0.3, turn 0.16/2.5/0.08 match Python/config. LQR ticks at mod10=0,3,5,8 (4/6 ms dt), history every 20 ms. After 1.15 s ramp require 0.30 continuous seconds of filtered abs(pitch,roll)<5° each, abs(gx,gy)<0.40 rad/s each, abs(v_est)<0.25 m/s, every raw and filtered hip within 0.08 rad of XML nominal. Require abs(stagger)<0.009 m at switch, five genuine frames, finite first action. Zero commands through 0.20 s smoothstep blend, live endpoints, first weight zero. Abort if no blend by 2.50 s or no Active by 2.72 s. Check criteria throughout blend externally, as readiness loss does not cancel it. No automatic command slew after either hold.
- **Route 2 discrepancy** — `rl_chassis_controller.cpp:781–869` records pre-hardware-limit, pre-scale LQR torque before blend and raw actor actions during blend. `REMOTE_DS5_INTEGRATION_BALANCE.md` and Python WalkHistory call for inversion of the previous applied command through blend. Predictor history also precedes final caps and scheduling. Compare [23–28] to reconstruction from synchronized delivered torque and q/dq, verify clipped transitions and correct or validate differences before loaded use.
- **Delay** — measure timestamped sensing→controller and controller→drive paths separately per actuator, reporting median/p95/max and jitter under load. BLE ACK, telemetry cadence and training delay do not measure these paths. LQR history holds six torques, actor history six normalized actions. No duplicate queues. First dt=4 ms sizes the predictor once by round(2d/dt), then replay uses the current alternating dt. At d=20 ms that is 10 entries replayed over nominal 40 or 60 ms versus 8 at fixed 200 Hz. Keep zero until measured symmetric delay and timestamped replay support a change. Only for independently verified 20 ms **each way** and validated predictor use disarmed `rl tune lqr_delay 0.020` as a candidate. Revert with `rl tune lqr_delay 0`. Asymmetry or >20 ms needs timing review.

## 5. Round 1 capture request and abort card

Coordinator to place refreshed `HARDWARE_STATUS.json`, `latest_snapshot.json` from `rl dump`, timestamped serial transcripts, raw packets and decoded CSVs in `telemetry/live/`. Include run ID, UTC and monotonic time alignment, build/weight identifier, parameter readbacks, wiring, actual mass/CoM, support load, start pose, stage, operator events and stop cause. Capture ≥5 s before and after each event, entire 60 s standby and every trial including failed starts. Preserve original timestamps and missing samples.

**Wire record** — `code/drivers/ds5_remote/protocol.h:200–232` and `BuildTelemetryFrame`. Expect 50 Hz, 84 bytes little endian, `sof0`=0xA5, `sof1`=0x5A, `msg_type`=0x82, `crc16` CRC-16/CCITT-FALSE on first 82 bytes. Log host receive time, `seq` modulo 256 and `uptime_ms`. Preserve all fields.

| Fields | Decode and checks |
|---|---|
| `rl_mode`, `rl_fault`, `status_flags`, `config_flags` | Modes 0 disabled, 1 SoftStart, 2 Active, 3 fault. Fault 1 IMU, 2 hip, 3 wheel, 4 tilt, 5 joint, 6 inference/invalid LQR, 7 timeout. Status bits 0–7 armed, HW enabled, IMU, hips, wheels, DS5 online, deadman, full model. Expect 0x7F during normal enabled DS5 headless trials. Config low 7 bits 0x5B for tau/ESC2+/4−. Bit 7 may be bridge-added. Config reports selected MIT mode, not forced blend output. |
| `q_body[4]`, `gyro_mrad_s[3]`, `acc_cm_s2[3]`, `imu_axis_code` | Divide wxyz by 32767, check norm within 0.01 of unity before normalizing. Up = [2(xz−wy),2(yz+wx),1−2(x²+y²)]. Pitch=atan2(−up_x,hypot(up_y,up_z)), roll=atan2(up_y,up_z). Gyro /1000 rad/s, acceleration /100 m/s². Cross-check serial up and RPY. |
| `q_hip_mrad[4]`, `p_hip_raw_mrad[4]`, `tau_hip_cNm[4]`, `dq_wheel_cs[2]`, `tau_wheel_mNm[2]` | Divide by 1000, 1000, 100, 100, 1000 respectively for rad, rad, N·m, rad/s, N·m. Compute LF−LR, RF−RR, LF−RF and LR−RR. Torque fields are computed commands. Raw positions may be newer than controller snapshot. |
| `cmd_vx_mmps`, `cmd_wz_mrad_s`, `cmd_dz_tenth_mm`, `torque_scale_pct` | Divide by 1000, 1000, 10000, 100. Commands are requested values before route holds/clamps. |
| `loop_hz`, `infer_last_us`, `infer_max_us`, `motor_online_mask`, `max_motor_temp_c`, `ds5_battery`, `link_meta` | Loop is a roughly 1 s window. Inference max is historical. Mask bits 0–5 LF/LR/RF/RR/L/R include state and wheel temperature checks. Peak temperature combines hip MOS and wheel readings, possibly stale. Link meta starts at zero on MCU. Capture 0x84 at 5 Hz for bridge_flags, sticks/triggers, buttons, counters and battery. |

**Missing fast evidence.** Serial `rl status` adds ages, bus, st, offsets, rpm, temperature, stack and inference counts. `rl dump` adds `standup_mode`, `armed`, `hw_enabled`, `mit_pure_torque`, `up_x/y/z`, `roll_deg/pitch_deg/yaw_deg` and SI commands/states. Neither a 50 Hz frame nor polling serial can prove stop timing, per-tick freshness or handoff. Request a synchronized buffered 500 Hz host/controller trace plus native bus timestamps, without blocking control. Include tick duration, misses, RX age/count, TX attempt/success/receipt, enable/disable, deadman age, raw finite flags, q/dq, q_ref, FF, gains, pre/post-clamp torque, applied MIT torque feedback, MOS/rotor temperatures, wheel RPM/current, drive faults, power and stop-current trace. Include actor input/action and timing at 50 Hz, LQR q filtered, v_est, L0_est, stagger, stable_s, ready_for_walk, blending, alpha and forced torque at their native rates. These require host instrumentation. A telemetry lock miss can present defaults and nonfinite values can pack as zero.

**Proposed external trips.** Apply fast decisions locally with independent cut and full catch. Use the stream for supervision and retrospective checks. Unavailable required evidence holds progression. Use tighter approved rig limits wherever applicable.

| During powered or standby verification | Stop or hold condition |
|---|---|
| State / communications | Unexpected enable, route, model, map, scale, nonzero static command, any fault, required online/deadman loss, mask ≠0x3F after acquisition, sensor invalidity or spontaneous restart. Stop on any new CAN error, TX failure, FIFO loss, or BO/EP/EW. Proposed age trips IMU >6 ms, wheel >10 ms, hip >50 ms standby or >16 ms active. |
| Timing | Reject CRC failure, sequence gap, frozen uptime, >40 ms telemetry silence, settled loop outside 490–510 Hz, failed inference, missed tick or inference ≥2000 µs. Review ≥1500 µs before another run. Ignore initial unset frequency only while disabled. Record first fault at source. |
| Posture / geometry | Enable only from level. Stop at up_z≤0.985 or abs(roll or pitch)≥10° even in Active, abs(gx or gy)≥1 rad/s, abs(q)≥0.80 rad, either differential ≤−1.16 or ≥1.06, or visible binding. Warn within 0.05 rad of a differential boundary. Stop symmetric static tests for same-end L/R mismatch >0.08 rad for 100 ms. |
| Wheel and torque | For these near-nominal trials stop at abs(output speed)≥3 rad/s suspended or ≥5 rad/s tethered/static/low speed, unexpected sign, wheel lift, slip, growing oscillation or tether catch. Stop for any command beyond profile allowing only quantization, measured overcurrent, or ≥95% of nonzero effective cap for ≥40 ms. Compare to the smaller speed/lift/hardware cap times scale. A zero cap requires zero command. |
| Temperature / supply | Hold at ≥50°C or rise ≥10°C in one trial, any drive warning, voltage sag >10% from pretrial baseline, or any approved V/A/W/regen limit breach. Hardware thresholds take precedence. |
| Transition | Stop on missed §4 deadline, dwell violation at switch, nonfinite action, stale history, missing first action, double PD or discontinuity outside verified replay. Never continue because the mode label alone says Active. |

Return per-run extrema, clipping duty, transition times, stop latencies, RMS pitch/roll, drift, per-ID age and dropout counts, inference and timing percentiles, and the first failing timestamp. Review one change at a time against a matched clean baseline. Until the release checks pass, the requested next round is passive and inhibited evidence only.
