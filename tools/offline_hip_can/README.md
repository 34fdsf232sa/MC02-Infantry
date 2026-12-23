# MC02 CAN2 离线复算

在 MC02-Infantry-deploy-v6.3 根目录运行。需要 Python 3.10+、requirements.txt 中两个包和 arm-none-eabi-nm。所有通信均为模拟。不要把归档下的历史 ELF 用于烧录，尤其是 70c58b17。

## 复算方法

历史输入放在 diagnostics/logs/，6 份镜像按 firmware.py 中完整 SHA-256 识别。before.elf、after.elf 和 incident-control.elf 已从历史目标文件和源码还原，哈希与原始构建记录一致。rebuild.py 记录了这一次重建步骤，依赖当时保留的原始构建目录和 before 快照。无需再链接。历史资料分析脚本 history.py、protocol.py、can_bus.py 默认写入原归档内各自子目录。下面在新目录运行主试验，仅复用已核对的历史命令和时间表。

    T=tools/offline_hip_can
    A=diagnostics/logs/20261218-213437-offline-elf-can
    D=$(mktemp -d diagnostics/logs/offline-repeat-XXXXXXXX)
    mkdir -p "$D/history"
    cp "$A"/*.elf "$D/"
    cp "$A"/history/{commands,loss}.csv "$D/history/"
    python3 -B "$T/run_matrix.py" "$D" --jobs 4
    python3 -B "$T/replay.py" "$D"
    python3 -B "$T/elf_bus.py" "$D"
    python3 -B "$T/check_loop.py" "$D"
    python3 -B "$T/preflight.py" "$D"
    python3 -B "$T/verify.py" "$D"

## 范围

- Unicorn 使用兼容 FP64 和 VSEL 的 ARM_MAX Thumb 后端。直接执行 STM32 ELF 的底盘构造、TaskLoop、上行命令处理、状态机、轮询、控制计算、OnCanIsr、在线判定和遥测编码。以 2 ms 虚拟节拍驱动，替代 FreeRTOS 同步与调度、IMU 硬件、时钟和 SendStdFrame。模拟内存内的桩不改磁盘 ELF。没有复现 MCU 周期、完整 RTOS、LibXR 队列、收发器、机械运动或小米内部固件。
- motors.py 模拟 ID 5/3/4/2 的协议回复，反馈位置固定，设定单位向上、双轮零速。matrix.csv 含 6 版 × 16 种场景。mode、fault、mask 来自 ELF，mit_end 是四髋有效反馈位。front_silent 明确注入静默，front_hb_only 仅心跳，front_setup_only 仅 SETUP。candidate 是合成 FE MOTOR EF。can_unavailable 仅在有 mc02_fdcan_tx_idle 入口的镜像有效。早期版本无持续待机查询，未收到心跳时显示 0x30 不能证明物理掉线。
- replay.py 取历史上行命令时序并对齐 2 ms。为还原已知的标定拒绝，向仿真 IMU 注入 0.035 rad/s，未据此推定实际拒绝原因。loss 按已知离线集合注入丢包，心跳时间取历史记录，仅用于核对超时。normal 默认回复有效。19:34 上车身份未回读，前后版本均跑作对照。
- elf_bus.py 重放 ELF 的 CAN2 提交序列，包含双轮 989/988 µs 周期背景帧。窗口为停机前 40 ms 到后 310 ms。假设控制器 FIFO 发送、同一虚拟时刻提交、TEC 初值 0、失败重试，反馈延迟 20 至 600 µs 的 9 档，3 档抖动、8 个相位和种子。帧长度考虑位填充，错误计数为简化模型。inhibit 人为假设电机在错误被动时锁止，无厂商依据，不代表标准 Bus-Off 行为。详见归档 bus/README.md。
- check_loop.py 取 100 µs 延迟、无抖动、相位 0，把模拟接收帧按 EOF 取毫秒时间戳送回正在执行的 ELF，在下一个调度点前依次交给 ISR，逐项比较输出帧时间、ID 和载荷。该短窗不另加自主心跳。verify.py 会检查输出，不可使用 -O。详见归档下的 matrix.csv、replay.csv、wire.csv、closed.csv 和 verify.log。
- history/README.md 与 protocol/README.md 解释实测计数、缺页和快照局限。排查持续离线需要同步的被动总线抓包与电机端电源观测。未确认真实回复延迟、重试和恢复行为，不能以模型测试比例推算实际故障概率。
