# MC02 底盘 CAN 总线与无线遥测诊断基线汇总（2026-11-03 至 2026-12-15）

> **文档原则**：本文档仅整理**原始日志、寄存器/源码核对参数、客观观测现象与未采集测量项**，不包含任何模型推论、因果归因或主观结论（已剥离非底盘平衡子系统记录）。

---

## 1. 硬件、时钟与协议参数基线（源码与寄存器核对）

### 1.1 STM32H723VGT6 时钟与 FDCAN 配置

- **系统时钟**：`HSE = 24 MHz`，`PLL1 (PLLM=2, PLLN=40, PLLP=1, PLLQ=4, PLLR=2)` → `SYSCLK = 480 MHz`，`HCLK = 240 MHz`，`PCLK1/2/3/4 = 120 MHz`，`PLL1Q = FDCANCLK = 120 MHz`。
- **FDCAN 初始化**：
  - 通道引脚：`FDCAN1` (`PD0/PD1`)、`FDCAN2` (`PB5/PB6`)、`FDCAN3` (`PD12/PD13`)。
  - 工作模式：Classic CAN，Normal 模式，`AutoRetransmission=ENABLE`，`TransmitPause=DISABLE`，`ProtocolException=DISABLE`。
  - 位时序：`NominalPrescaler=8`，`NominalTimeSeg1=11`，`NominalTimeSeg2=3`，`NominalSyncJumpWidth=3` → `1.000000 Mbps`，`15 TQ/bit`，采样点 `80.0%`。
  - RAM 与 FIFO：`TxFifoQueueElmtsNbr=32`，`RxFifo0ElmtsNbr=32`（`FDCAN1` `RxFifo1ElmtsNbr=0`；`FDCAN2/3` `RxFifo1ElmtsNbr=32`），`MessageRAMOffset = 0 / 0x406 / 0x812`。
- **2026-11-27 修正前历史寄存器快照**：
  - `FDCAN_CCCR=0x00001040 (DAR=1)`、`FDCAN_NBTP=0x00170101`（`NBRP=23->24, NTSEG1=1->2, TSEG2=1->2`, `1.000 Mbps`, `60%` 采样点）、`TXBTO=0x0`、`TXBCF=0xFFFFFFFF`、`IR=0x08000000 (PEA=1)`。

### 1.2 总线节点、帧 ID、掩码与超时常量

- **4× 铁蛋关节电机 `[LF, LR, RF, RR]`**：
  - TX Standard ID：`{0x005, 0x003, 0x004, 0x002}`。
  - 共享 RX Standard ID：`0x006`（`data[0] & 0x0F` 为电机 ID，`data[0] >> 4` 为状态位）。
  - MIT 范围：`{p_max=12.5, v_max=45.0, t_max=18.0, kp_max=500, kd_max=5}`；`hip_signs_ = {-1, -1, +1, +1}`；`kPresetHipZeroOffsets = {0.1679, -1.9874, -0.1683, 1.9870}` rad（`168, -1987, -168, 1987` mrad）。
  - 空闲 ~1 Hz 心跳帧原样：`{mid, 0xFE, 0x01, 0x00, 0x4C, 0x59, 0x4A, 0xEF}`。
- **2× DJI M3508 + C620 轮电机 `[L, R]`**：
  - TX `0x200`，RX `0x202`（ESC 2，实测 ~1011 Hz）与 `0x204`（ESC 4，实测 ~1012 Hz），`wheel_signs_ = {+1, -1}`。
- **在线掩码与无线链路常量**：
  - `motor_online_mask`：`bit0=LF(ID5)`、`bit1=LR(ID3)`、`bit2=RF(ID4)`、`bit3=RR(ID2)`、`bit4=Whl_L(0x202)`、`bit5=Whl_R(0x204)`（`0x5 = 0b0101 = LF + RF`）。
  - 控制周期 `kControlPeriodMs = 2U`（500 Hz），电机离线超时 `kMotorTimeoutMs = 120U`。
  - UART7 `921600 8N1`，`Ds5PollTask` 周期 `2 ms`，`DS5_REMOTE_TIMEOUT_MS = 80`，50 Hz `0x82`（84 B）遥测帧，5 Hz `0x84`（36 B）桥接状态帧。

---

## 2. 本沙盒收录的底盘/轮电机基线日志（`telemetry/baseline/`）

| 文件路径 | 大小 | 内容摘要（纯客观记录） |
| --- | --- | --- |
| `telemetry/baseline/2026-12-14_ble_lf_rf_can.log` | 6,199 B | 2026-12-14 `20:22:17.762`–`20:22:39.973` BLE 日志：仅接 LF+RF，`10/10` 次 `cmd=2` ACK `22–53 ms`，每次 `mask=0x5` 持续 ~120 ms 后回 `0x0` |
| `telemetry/baseline/chassistest_25s_20261203_150333.log` | 1,418 B | 2026-12-03 `chassistest 800 -800 25`（FDCAN1 4 关节 + 2 轮全接）：t=12s 时 W4 达 `-9007 rpm` 触发超速保护中止 |
| `telemetry/baseline/chassistest_25s_20261203_150612.log` | 2,298 B | 2026-12-03 `chassistest 3000 -3000 25`（FDCAN1 4 关节 + 2 轮全接）：25s 正常完成，4 关节均按目标位置运动 |
| `telemetry/baseline/wheels_60s_20261203_152029.log` / `.csv` | 13,713 B / 18,059 B | 2026-12-03 轮电机 60s 采样日志与 CSV |
| `telemetry/baseline/wheels_pid_sweep_20261203_160636.log` / `.csv` | 63,969 B / 61,605 B | 2026-12-03 轮电机 PID 扫频日志与 CSV |

---

## 3. 已知底盘总线与诊断问题清单（`BUS-01` .. `BUS-11`，无模型推论）

| 编号 | 现象 / 源码位置（纯客观记录） | 对应基线记录 |
| --- | --- | --- |
| **BUS-01** | **4 关节全接时节点离线 / ID 5 间歇掉线**：2026-12-01 `modules_60s` 75 次采样中 `mi2/3/4=75/75`、`mi5=0/75`（`tec/rec/lec/ovf=0`）；2026-12-08 FDCAN1 全接 4 关节 + 2 轮且 `TEC=0 REC=0 LEC=0 BO=0 EP=0 EW=0 TxFree=32` 时，插紧/固定后 `mi 5 ping` 连续回复 `1/1`、`3/3`、`4/4`，随后在 `rl ping`/`rl cal` 后 ID 5 `age` 递增为 `19405ms -> 19855ms -> 97845ms -> 98395ms -> 533638ms -> 534838ms` 且 `0x006` 掩码退化为 `0x1C (2 3 4)`，同时 ID 2/3/4 维持 `age=9..10ms`；2026-12-14 测试者陈述“4 个电机只要全部连接，就必定有一个电机根本无法通信”，而仅保留 LF+RF 时 10/10 次返回 `mask=0x5`。 | 2026-12-01/08/14 测试、`2026-12-14_ble_lf_rf_can.log` |
| **BUS-02** | **历史 TX 错误（`LEC=4 Bit1Error`）、`EP/EW` 与 TX 队列打满及电阻读数记录**：2026-11-26 至 11-30 期间 FDCAN2/FDCAN1 出现 `TEC=136..248, REC=0..127, LEC=4, EP=1, EW=1, TxFree=31->7->6` 与 `m3508 tx失败 464/488`；11-30 万用表测量记录“欧姆档6m下读数0.197”、“打开了两个c620的120欧姆，现在是0.285”；而 12-01（无 C620）与 12-03（FDCAN1 全接 4 关节 + 2 轮跑完 `chassistest`）均为 `TEC=0 REC=0 LEC=0`。 | 2026-11-26..12-03 诊断 |
| **BUS-03** | **小米 `0x006` 空闲心跳帧未在 `OnCanIsr()` 过滤**：`mit_motor.hpp` 已定义 `IsXiaomiHeartbeatFrame()`（匹配 `{mid, 0xFE, 0x01, 0x00, 0x4C, 0x59, 0x4A, 0xEF}`），但旧版 `chassis_balance_app.cpp` 未调用该函数过滤，`0x006` 心跳帧进入 `MitFeedback::Decode()` 后解算为 `p_mot=12.305 rad, temp=74°C`。 | `mit_motor.hpp`、`chassis_balance_app.cpp` |
| **BUS-04** | **`SendZeroGainHipPing(true)` 同步连续入队 12 帧且无帧间间隔**：旧版 `chassis_balance_app.cpp` 在单次调用中依次为 4 个髋关节各发送 3 帧（总计 12 帧标准帧）至 FDCAN1，中间无延时或节流；4 个关节共用 RX ID `0x006`。 | `chassis_balance_app.cpp` |
| **BUS-05** | **`!is_armed` 状态无周期性 CAN 发送、Ping 立即读快照且 `0x82` 掩码 120 ms 后归零**：旧版在未解锁态不主动发 CAN 帧；`DS5_ACT_PING_SENSORS` 在调用 `SendZeroGainHipPing(true)` 后未等待 CAN 回包即读取离线快照与 `0x80` ACK；`kMotorTimeoutMs = 120U` 使 50 Hz `0x82` 遥测中的 `mask=0x5` 仅维持 ~120 ms（6 帧）后回到 `0x0`。 | `chassis_balance_app.cpp`、`2026-12-14_ble_lf_rf_can.log` |
| **BUS-06** | **无符号 `uint32_t` 时间戳下溢**：旧版 CLI 与 `PrintStatus()` 在未收到帧时输出 `4294967285..4294967293ms`（`uint32_t` 下溢）。 | `chassis_balance_app.cpp` |
| **BUS-07** | **`third_party/libxr` H7 DLC 编码差异与分支分叉**：远端 `third_party/libxr` 中 `stm32_canfd.cpp` 曾存在 G4 `0..8` DLC 与 H7 `n << 16` 差异（本地需确认 H7 DLC 补丁）。 | `third_party/libxr` |
| **BUS-08** | **未接线总线发送测试帧后停留在 `EP=1, EW=1`**：对未接设备的 FDCAN 通道执行探测后，对应通道长期保持 `TEC=128, REC=0, LEC=3 (AckError), BO=0, EP=1, EW=1`。 | 2026-11-27 诊断 |
| **BUS-09** | **2026-12-14 Wi-Fi SoftAP UDP 遥测出现 `seq breaks=2` 与 `loop_hz=300` 帧**：同一天 `192.168.4.1:14550` UDP 抓包统计 `298×0x82 (84 B) + 36×0x84 (36 B), invalid=0`，其中 `seq breaks=2`，`17/298` 帧报告 `loop_hz=300`（`281` 帧为 `500`）；同日 BLE 日志 `PICO flags=60`，0 断连、0 `seq` 跳变、0 CRC 错误。 | `2026-12-14_ble_lf_rf_can.log` |
| **BUS-10** | **2026-12-14 无线 SWD 超时且 `0x82` 不含 FDCAN 错误计数**：5 次 SWD 探测均返回超时，且旧版 84 B `0x82` 帧未携带 FDCAN `ECR`/`PSR`/`IR`，故 2026-12-14 现场实时 FDCAN 错误计数未采集。 | `drivers/include/ds5_remote/protocol.h` |
| **BUS-11** | **2026-12-14 电源电参数未采集**：当日未采集到总线电压/电流/功率（此前记录为 11-04 `24.589V/-0.179A/4.402W` 与 11-27 `20.982V/-0.269A/5.651W`、`20.732V/-0.272A/5.640W`）。 | 2026-11-04 / 11-27 记录 |

---

## 4. 并行排查与采集方向（供调参前总线体检核对）

- **物理层与节点组合排查**：断电测量总线端到端 `CANH–CANL` 静态直流电阻，并在“单电机逐一接入 → 两两接入 → 3 电机 → 4 关节全接”每种组合下记录 `TEC/REC/LEC/BO/EP/EW` 与 `0x006` 掩码。
- **采集与诊断验证**：确认 `uint32_t` 下溢修复、小米 `0x006` 心跳过滤、Ping 节流与被动体检（零 CAN TX）行为。
- **遥测与供电核对**：实机测试前采集总线电压/电流、实时 FDCAN 错误计数与 `0x82` 遥测丢包情况。
