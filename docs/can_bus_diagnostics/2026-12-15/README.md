# MC02 底盘 CAN 总线与无线遥测诊断原始资料汇总（2026-11-03 至 2026-12-15）

> **文档原则**：本文档仅整理**原始日志、寄存器/源码核对参数、客观观测现象与未采集测量项**，不包含任何模型推论、因果归因或主观结论。

---

## 1. 仓库与代码基线对照

| 项目 | 仓库 / 分支 / 提交 | 说明 |
| --- | --- | --- |
| 主干基线 | `34fdsf232sa/MC02-Infantry` `main` (`1e3ac86`) | `bsp/mc02/Core/Src/main.c`、`bsp/mc02/Core/Src/fdcan.c`、`drivers/include/drivers/mit_motor.hpp`、`bsp/mc02/User/chassis_balance_app.{hpp,cpp}`、`bsp/mc02/User/app_main.cpp` |
| 无线调试分支 | `34fdsf232sa/MC02-Infantry` `feat/rl-chassis-balance-v1` (`180c58d`) | 2026-12-14 BLE/UDP 实测固件基线；包含 `DS5_ACT_PING_SENSORS`、`BuildTelemetryFrame`（84 B `0x82`）、`ds5_telemetry_frame_t`（`drivers/include/ds5_remote/protocol.h`） |
| 上位机与桥接 | `34fdsf232sa/MC02-DS5-Remote` `main` (`7a152fc`, Release `v2.2.0`) | Pico 2 W BLE NUS (`6E400001-B5A3-F393-E0A9-E50E24DCCA9E`)、Wi-Fi SoftAP UDP (`192.168.4.1:14550`, `WIFI_SUBSCRIBER_TTL_MS=6000`)、Android `CONNECTION_PRIORITY_HIGH` |
| 子模块指针 | `third_party/libxr` (`4e9670164541b6af6b600a6d544115a9b3e49d98`) | 远端指针位于 `4e96701`；本地工作区存在未提交的 `driver/st/stm32_canfd.cpp:46-85` H7 DLC 补丁 |
| 实测主板 UID | `001C0028-32335111-31333635`（底盘板）；`00130025-32335111-32373837`（对比测试板） | 记录于 2026-12-08 `selftest` 与会话串口输出 |

---

## 2. 实测硬件、时钟与协议参数（源码与寄存器核对）

### 2.1 STM32H723VGT6 时钟与 FDCAN 配置

- **系统时钟**（`bsp/mc02/Core/Src/main.c:216-254`）：`HSE = 24 MHz`，`PLL1 (PLLM=2, PLLN=40, PLLP=1, PLLQ=4, PLLR=2)` → `SYSCLK = 480 MHz`，`HCLK = 240 MHz`，`PCLK1/2/3/4 = 120 MHz`，`PLL1Q = FDCANCLK = 120 MHz`。
- **FDCAN 初始化**（`bsp/mc02/Core/Src/fdcan.c:32-270`）：
  - 通道引脚：`FDCAN1` (`PD0/PD1`)、`FDCAN2` (`PB5/PB6`)、`FDCAN3` (`PD12/PD13`)。
  - 工作模式：Classic CAN，Normal 模式，`AutoRetransmission=ENABLE`，`TransmitPause=DISABLE`，`ProtocolException=DISABLE`。
  - 位时序：`NominalPrescaler=8`，`NominalTimeSeg1=11`，`NominalTimeSeg2=3`，`NominalSyncJumpWidth=3` → `1.000000 Mbps`，`15 TQ/bit`，采样点 `80.0%`。
  - RAM 与 FIFO：`TxFifoQueueElmtsNbr=32`，`RxFifo0ElmtsNbr=32`（`FDCAN1` `RxFifo1ElmtsNbr=0`；`FDCAN2/3` `RxFifo1ElmtsNbr=32`），`MessageRAMOffset = 0 / 0x406 / 0x812`。
- **2026-11-27 修正前历史寄存器快照**（`logs/can_test_20261127_094447.log:67-74`）：
  - `FDCAN_CCCR=0x00001040 (DAR=1)`、`FDCAN_NBTP=0x00170101`（`NBRP=23->24, NTSEG1=1->2, TSEG2=1->2`, `1.000 Mbps`, `60%` 采样点）、`TXBTO=0x0`、`TXBCF=0xFFFFFFFF`、`IR=0x08000000 (PEA=1)`。

### 2.2 总线节点、帧 ID、掩码与超时常量

- **4× 铁蛋关节电机 `[LF, LR, RF, RR]`**（`chassis_balance_app.hpp:145-149`、`chassis_balance_app.cpp:24-27`、`mit_motor.hpp:27-76`）：
  - TX Standard ID：`{0x005, 0x003, 0x004, 0x002}`。
  - 共享 RX Standard ID：`0x006`（`data[0] & 0x0F` 为电机 ID，`data[0] >> 4` 为状态位）。
  - MIT 范围：`{p_max=12.5, v_max=45.0, t_max=18.0, kp_max=500, kd_max=5}`；`hip_signs_ = {-1, -1, +1, +1}`；`kPresetHipZeroOffsets = {0.1679, -1.9874, -0.1683, 1.9870}` rad（`168, -1987, -168, 1987` mrad）。
  - 空闲 ~1 Hz 心跳帧原样：`{mid, 0xFE, 0x01, 0x00, 0x4C, 0x59, 0x4A, 0xEF}`。
- **2× DJI M3508 + C620 轮电机 `[L, R]`**（`chassis_balance_app.hpp:151-153`）：
  - TX `0x200`，RX `0x202`（ESC 2，实测 ~1011 Hz）与 `0x204`（ESC 4，实测 ~1012 Hz），`wheel_signs_ = {+1, -1}`。
- **在线掩码与无线链路常量**（`180c58d:chassis_balance_app.cpp:978-994`、`180c58d:drivers/include/ds5_remote/protocol.h`、`app_main.cpp:1947`）：
  - `motor_online_mask`：`bit0=LF(ID5)`、`bit1=LR(ID3)`、`bit2=RF(ID4)`、`bit3=RR(ID2)`、`bit4=Whl_L(0x202)`、`bit5=Whl_R(0x204)`（`0x5 = 0b0101 = LF + RF`）。
  - 控制周期 `kControlPeriodMs = 2U`（500 Hz），电机离线超时 `kMotorTimeoutMs = 120U`。
  - UART7 `921600 8N1`，`Ds5PollTask` 周期 `2 ms`，`DS5_REMOTE_TIMEOUT_MS = 80`，50 Hz `0x82`（84 B）遥测帧，5 Hz `0x84`（36 B）桥接状态帧。

---

## 3. 原始日志与附件索引（`logs/` 共 27 个文件）

> **脱敏说明**：仅对 `logs/can_test_20261127_094447.log`（第 4、61 行）与 `logs/can2_80pct_20261127_095613.log`（第 4、86 行）中的 WPM `ap_ssid` 字段替换为 `"<REDACTED>"`，以及 `logs/2026-11-03_to_2026-12-14_transcript_bus_extract.log` 中 `L3169` 的 `ap_ssid` 替换为 `"<SCRUBBED>"` 并剔除本地路径、网卡名与无关网络扫描信息；其余所有总线数据与设备输出均保持原样。

### 3.1 2026-12-14 无线 App 实测关键帧

![2026-12-14 App 零增益体检关键帧](logs/2026-12-14_app_screen_keyframes.jpg)

- `logs/2026-12-14_app_screen_keyframes.jpg`（499,680 B，1254×1832）：截取自 2026-12-14 18:39:05 App 录屏（已裁剪顶部状态栏），第 `f=133 (2.42s)` 帧显示 `OK 18:39:08 [总线零增益体检] 执行成功`，LF `PASS (p=-0.775 rad | q=+0.943 rad)`、RF `PASS (p=-0.693 rad | q=-0.525 rad)`；至 `f=165 (3.01s)` 帧时界面已恢复为 `WAIT`。

### 3.2 核心诊断与总线日志清单

| 文件路径 | 大小 / 行数 | 内容摘要（纯客观记录） |
| --- | --- | --- |
| [logs/2026-11-03_to_2026-12-14_transcript_bus_extract.log](logs/2026-11-03_to_2026-12-14_transcript_bus_extract.log) | 69,331 B / 1,292 L | 2026-11-03 至 2026-12-14 共 54 段串口 CLI / WPM / UDP 抓包 / EmberProbe 返回与接线操作陈述原样 |
| [logs/2026-12-14_ble_lf_rf_can.log](logs/2026-12-14_ble_lf_rf_can.log) | 6,199 B / 79 L | 2026-12-14 `20:22:17.762`–`20:22:39.973` BLE 日志：仅接 LF+RF，`10/10` 次 `cmd=2` ACK `22–53 ms`，每次 `mask=0x5` 持续 ~120 ms 后回 `0x0` |
| [logs/m3508_20261126_142932.log](logs/m3508_20261126_142932.log) | 2,005 B / 47 L | 2026-11-26 FDCAN1 M3508 ID2/ID4 800 mA 测试，转速 0 rpm，0x006 约 6 Hz 心跳 |
| [logs/can_diag_20261126_143222.log](logs/can_diag_20261126_143222.log) | 3,162 B / 61 L | 2026-11-26 FDCAN1 诊断：`send0 1` 后 `TEC=8`，`mi 3 ping` 返回 `03 FE 01 00 4C 59 4A EF`（解算 `12305 mrad / 74°C`） |
| [logs/can_test_20261127_094447.log](logs/can_test_20261127_094447.log) | 4,510 B / 74 L | 2026-11-27 60% 采样点 + DAR=1 快照：FDCAN2 `TEC=152->160, EP=1, EW=1, TXBTO=0, TXBCF=0xFFFFFFFF, PEA=1`；WPM `20.982V/-0.269A/5.651W` |
| [logs/can2_80pct_20261127_095613.log](logs/can2_80pct_20261127_095613.log) | 5,585 B / 96 L | 2026-11-27 80% 采样点 + 自动重传：FDCAN2 `TEC=136, REC=127, LEC=4, TxFree=31->7->6`，`m3508 tx失败 464/488`，`mi 2..5 ping` 无反馈 |
| [logs/modules_60s_20261201_160857.log](logs/modules_60s_20261201_160857.log) | 96,550 B / 2,007 L | 2026-12-01 60s 联合采样原始日志（无 C620）：4 关节在线测试详情 |
| [logs/modules_60s_20261201_160857.csv](logs/modules_60s_20261201_160857.csv) | 6,487 B / 76 L | 2026-12-01 60s 采样表（75 条样本）：`mi2/3/4=75/75`，`mi5=0/75`，`tec/rec/lec/ovf` 最大值均为 `0` |
| [logs/chassistest_25s_20261203_150333.log](logs/chassistest_25s_20261203_150333.log) | 1,418 B / 22 L | 2026-12-03 `chassistest 800 -800 25`（FDCAN1 4 关节 + 2 轮全接）：t=12s 时 W4 达 `-9007 rpm` 触发超速保护中止 |
| [logs/chassistest_25s_20261203_150612.log](logs/chassistest_25s_20261203_150612.log) | 2,298 B / 33 L | 2026-12-03 `chassistest 3000 -3000 25`（FDCAN1 4 关节 + 2 轮全接）：25s 正常完成，4 关节均按目标位置运动 |
| [logs/wheels_60s_20261203_152029.log](logs/wheels_60s_20261203_152029.log) / [.csv](logs/wheels_60s_20261203_152029.csv) | 13,713 B / 18,059 B | 2026-12-03 轮电机 60s 采样日志与 CSV |
| [logs/w4_breakin_120s_20261203_153642.log](logs/w4_breakin_120s_20261203_153642.log) / [.csv](logs/w4_breakin_120s_20261203_153642.csv) | 54,574 B / 47,147 B | 2026-12-03 W4 120s 磨合日志与 CSV |
| [logs/wheels_pid_sweep_20261203_160636.log](logs/wheels_pid_sweep_20261203_160636.log) / [.csv](logs/wheels_pid_sweep_20261203_160636.csv) | 63,969 B / 61,605 B | 2026-12-03 轮电机 PID 扫频日志与 CSV |

### 3.3 其他历史电机单测日志（`logs/other_motor_tests/`，10 个文件）

- [20261117_5000rpm_40s.log](logs/other_motor_tests/20261117_5000rpm_40s.log) (2,777 B / 45 L)
- [20261118_082604.log](logs/other_motor_tests/20261118_082604.log) (2,819 B / 46 L) & [20261118_082604.csv](logs/other_motor_tests/20261118_082604.csv) (965 B / 22 L)
- [20261118_083842.log](logs/other_motor_tests/20261118_083842.log) (103,589 B / 1,636 L) & [20261118_083842.csv](logs/other_motor_tests/20261118_083842.csv) (36,494 B / 817 L)
- [20261118_102750.log](logs/other_motor_tests/20261118_102750.log) (103,589 B / 1,636 L) & [20261118_102750.csv](logs/other_motor_tests/20261118_102750.csv) (36,497 B / 817 L)
- [loader_20261125_160214.log](logs/other_motor_tests/loader_20261125_160214.log) (911 B / 4 L)
- [loader_3000rpm_300s_20261125_180859.log](logs/other_motor_tests/loader_3000rpm_300s_20261125_180859.log) (3,474 B / 56 L) & [loader_3000rpm_300s_20261125_180859.csv](logs/other_motor_tests/loader_3000rpm_300s_20261125_180859.csv) (1,964 B / 53 L)

---

## 4. 目前所有已知总线与诊断问题清单（`BUS-01` .. `BUS-11`，无模型推论）

| 编号 | 现象 / 源码位置（纯客观记录） | 对应证据 |
| --- | --- | --- |
| **BUS-01** | **4 关节全接时节点离线 / ID 5 间歇掉线**：2026-12-01 `modules_60s` 75 次采样中 `mi2/3/4=75/75`、`mi5=0/75`（`tec/rec/lec/ovf=0`）；2026-12-08 FDCAN1 全接 4 关节 + 2 轮且 `TEC=0 REC=0 LEC=0 BO=0 EP=0 EW=0 TxFree=32` 时，插紧/固定后 `mi 5 ping` 连续回复 `1/1`、`3/3`、`4/4`，随后在 `rl ping`/`rl cal` 后 ID 5 `age` 递增为 `19405ms -> 19855ms -> 97845ms -> 98395ms -> 533638ms -> 534838ms` 且 `0x006` 掩码退化为 `0x1C (2 3 4)`，同时 ID 2/3/4 维持 `age=9..10ms`；2026-12-14 测试者陈述“4 个电机只要全部连接，就必定有一个电机根本无法通信”，而仅保留 LF+RF 时 10/10 次返回 `mask=0x5`。 | `logs/modules_60s_20261201_160857.csv`；`transcript_bus_extract.log` (`L9048..L9472`, `L11247`)；`logs/2026-12-14_ble_lf_rf_can.log` |
| **BUS-02** | **历史 TX 错误（`LEC=4 Bit1Error`）、`EP/EW` 与 TX 队列打满及电阻读数记录**：2026-11-26 至 11-30 期间 FDCAN2/FDCAN1 出现 `TEC=136..248, REC=0..127, LEC=4, EP=1, EW=1, TxFree=31->7->6` 与 `m3508 tx失败 464/488`；11-30 万用表测量记录“欧姆档6m下读数0.197”、“打开了两个c620的120欧姆，现在是0.285”；而 12-01（无 C620）与 12-03（FDCAN1 全接 4 关节 + 2 轮跑完 `chassistest`）均为 `TEC=0 REC=0 LEC=0`。 | `logs/can_diag_20261126_143222.log`；`logs/can_test_20261127_094447.log`；`logs/can2_80pct_20261127_095613.log`；`transcript_bus_extract.log` (`L4842..L4926`, `L5162`) |
| **BUS-03** | **小米 `0x006` 空闲心跳帧未在 `OnCanIsr()` 过滤**：`drivers/include/drivers/mit_motor.hpp:74-76` 已定义 `IsXiaomiHeartbeatFrame()`（匹配 `{mid, 0xFE, 0x01, 0x00, 0x4C, 0x59, 0x4A, 0xEF}`），但 `bsp/mc02/User/chassis_balance_app.cpp:111-130`（`1e3ac86` 与 `180c58d` 均如此）未调用该函数过滤，`0x006` 心跳帧进入 `MitFeedback::Decode()` 后解算为 `p_mot=12.305 rad, temp=74°C`。 | `mit_motor.hpp:74-76`；`chassis_balance_app.cpp:111-130`；`logs/can_diag_20261126_143222.log:47-49`；`transcript_bus_extract.log` (`L8579`) |
| **BUS-04** | **`SendZeroGainHipPing(true)` 同步连续入队 12 帧且无帧间间隔**：`1e3ac86:chassis_balance_app.cpp:391-410` 与 `180c58d:chassis_balance_app.cpp:396-415` 在单次调用中依次为 4 个髋关节各发送 3 帧（总计 12 帧标准帧）至 FDCAN1，中间无延时或节流；4 个关节共用 RX ID `0x006`。 | `chassis_balance_app.cpp:391-410` (`1e3ac86`) / `:396-415` (`180c58d`) |
| **BUS-05** | **`!is_armed` 状态无周期性 CAN 发送、Ping 立即读快照且 `0x82` 掩码 120 ms 后归零**：`180c58d:chassis_balance_app.cpp:643-648` 在未解锁态不主动发 CAN 帧；`DS5_ACT_PING_SENSORS` (`:974-998`) 在调用 `SendZeroGainHipPing(true)` 后未等待 CAN 回包即读取离线快照与 `0x80` ACK；`kMotorTimeoutMs = 120U`（`:20`）使 50 Hz `0x82` 遥测中的 `mask=0x5` 仅维持 ~120 ms（6 帧）后回到 `0x0`。 | `180c58d:chassis_balance_app.cpp:20,643-648,974-998`；`logs/2026-12-14_ble_lf_rf_can.log`；`logs/2026-12-14_app_screen_keyframes.jpg` |
| **BUS-06** | **无符号 `uint32_t` 时间戳下溢**：`bsp/mc02/User/app_main.cpp:101,132`（`can` 命令）与 `bsp/mc02/User/chassis_balance_app.cpp:742,795,818`（`PrintStatus()`）均输出 `距今4294967285..4294967293ms` 或 `Whl[L]/[R] age=4294967285ms / 4294967283ms`。 | `app_main.cpp:101,132`；`chassis_balance_app.cpp:742,795,818`；`logs/can2_80pct_20261127_095613.log`；`transcript_bus_extract.log` (`L4842..L9472`) |
| **BUS-07** | **`third_party/libxr` H7 DLC 编码差异与分支分叉**：远端 `third_party/libxr` (`4e96701`) 中 `driver/st/stm32_canfd.cpp:46-85` 使用 G4 `0..8` DLC 而非 H7 `n << 16`（本地工作区存在未提交补丁）；同时 `origin/main` (`1e3ac86`) 与 `origin/feat/rl-chassis-balance-v1` (`180c58d`) 代码已分叉（`main` 未合入无线校准/50Hz 遥测/`DS5_ACT_PING_SENSORS`）。 | `git diff third_party/libxr`；`origin/main` (`1e3ac86`) vs `origin/feat/rl-chassis-balance-v1` (`180c58d`) |
| **BUS-08** | **未接线总线发送测试帧后停留在 `EP=1, EW=1`**：对未接设备的 FDCAN 通道执行 `send0`、`mi` 或 `ht` 探测后，对应通道长期保持 `TEC=128, REC=0, LEC=3 (AckError), BO=0, EP=1, EW=1`。 | `logs/can_test_20261127_094447.log`；`logs/can2_80pct_20261127_095613.log`；`transcript_bus_extract.log` (`L4842..L4912`, `L7222`) |
| **BUS-09** | **2026-12-14 Wi-Fi SoftAP UDP 遥测出现 `seq breaks=2` 与 `loop_hz=300` 帧**：同一天 `192.168.4.1:14550` UDP 抓包统计 `298×0x82 (84 B) + 36×0x84 (36 B), invalid=0`，其中 `seq breaks=2`，`17/298` 帧报告 `loop_hz=300`（`281` 帧为 `500`）；同日 BLE 日志 `PICO flags=60`，0 断连、0 `seq` 跳变、0 CRC 错误。 | `transcript_bus_extract.log` (`L12163`)；`logs/2026-12-14_ble_lf_rf_can.log` |
| **BUS-10** | **2026-12-14 无线 SWD 超时且 `0x82` 不含 FDCAN 错误计数**：5 次 `probe_scan_targets`（`Horco CMSIS-DAP`, `stm32h7x.cfg`）均返回 `OPENOCD_TIMEOUT`，且 `180c58d` 的 84 B `0x82` 帧未携带 FDCAN `ECR`/`PSR`/`IR`，故 2026-12-14 现场实时 FDCAN 错误计数未采集。 | `transcript_bus_extract.log` (`L12330..L12985`)；`180c58d:protocol.h` |
| **BUS-11** | **2026-12-14 WPM AP 未返回 JSON 电参数**：当日访问 WPM AP 仅返回 gzip 压缩的 `/provision.html`（`<title>WiFi 配网</title>`），故 2026-12-14 现场总线电压/电流/功率未采集（此前记录为 11-04 `24.589V/-0.179A/4.402W` 与 11-27 `20.982V/-0.269A/5.651W`、`20.732V/-0.272A/5.640W`）。 | `transcript_bus_extract.log` (`L3169`, `L12453`)；`logs/can_test_20261127_094447.log`；`logs/can2_80pct_20261127_095613.log` |

---

## 5. 多线并行待排查与待采集清单（未包含任何预判）

- [ ] **线 A（物理层与节点组合排查）**：在断电状态下测量总线端到端 `CANH–CANL` 静态直流电阻（区分 120 Ω 终端开启数量与线束拓扑），并在“单电机逐一接入 → 两两接入 → 3 电机 → 4 关节全接”每种组合下记录 `can` 命令输出的 `TEC/REC/LEC/BO/EP/EW` 与 `0x006` 掩码。
- [ ] **线 B（软件采集增强与 Bug 修复）**：修复 `BUS-06`（`app_main.cpp:101,132` 与 `chassis_balance_app.cpp:742,795,818` 无符号下溢）、处理 `BUS-03`（`OnCanIsr()` 心跳过滤）、核对 `BUS-04`（`SendZeroGainHipPing` 发包节流与 `0x80`/`0x82` 时序），并将 FDCAN `ECR`/`PSR`/`IR` 纳入遥测或 CLI 体检输出（解决 `BUS-10` 盲区）。
- [ ] **线 C（30s 连续总线体检与单/多节点对比数据采集）**：在 `feat/rl-chassis-balance-v1` 完成 30s 连续零增益总线体检命令后，采集 4 关节全接及各单腿子集下的逐秒 RX/TX 计数与 `TEC/REC/LEC` 原始记录。
- [ ] **线 D（`third_party/libxr` 与分支对齐）**：核对 `third_party/libxr` (`4e96701`) 中 H7 FDCAN DLC 补丁的落地状态，以及 `main` (`1e3ac86`) 与 `feat/rl-chassis-balance-v1` (`180c58d`) 的差异合并计划。
- [ ] **线 E（无线链路与现场供电遥测）**：补齐 WPM 实时电压/电流/功率记录（`BUS-11`）、排查 SWD `OPENOCD_TIMEOUT`（`BUS-10`）与 Wi-Fi UDP `seq breaks=2` / `loop_hz=300`（`BUS-09`）。
