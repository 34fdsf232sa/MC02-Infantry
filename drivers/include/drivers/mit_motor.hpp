#pragma once

// MIT 运控协议编解码（铁蛋关节电机 / 达妙风格）。纯函数，无硬件依赖，可在主机上单测。
//
// 帧格式（标准帧，8 字节，大端位序）：
//   指令  [0:1] 位置 16 位 | [2] 速度[11:4] | [3] 速度[3:0]<<4 | kp[11:8] | [4] kp[7:0]
//         [5] kd[11:4] | [6] kd[3:0]<<4 | 力矩[11:8] | [7] 力矩[7:0]
//   反馈  [0] 状态<<4 | 电机ID | [1:2] 位置 16 位 | [3] 速度[11:4] | [4] 速度[3:0]<<4 | 力矩[11:8]
//         [5] 力矩[7:0] | [6] MOS 温度 (int8) | [7] 转子温度 (int8)
//   模式帧  FF FF FF FF FF FF FF {FC 使能, FD 失能, FE 存零点, FB 清错误}
//
// 由原 F4 固件 mi_motor.c 移植，并修正了其中三处错误（见 tests/test_mit_motor.cpp）：
//   1. 指令取 -Max 时编码为 -1，截断成无符号后变成 +Max（符号翻转），并溢出到相邻字段；
//   2. 反馈位置用 Math_Endian_Reverse_16_(&x, &x) 原地交换字节，结果两个字节都变成高字节；
//   3. 反馈状态读 CAN_ID 字段右移 4 位，恒为 0。

#include <array>
#include <cstdint>

namespace drivers {

using CanPayload = std::array<std::uint8_t, 8>;

// 量程必须与电机上位机里设置的 PMAX / VMAX / TMAX 一致。
// 原固件发送侧用 Angle_Max，接收侧却把位置硬编码成 ±12.5；本模块收发统一用 p_max，
// 该值是否与实际电机一致需要上板实测确认（见 README）。
struct MitRange {
  float p_max;        // 位置量程 (rad)，对称 ±p_max
  float v_max;        // 速度量程 (rad/s)
  float t_max;        // 力矩量程 (N·m)
  float kp_max = 500.0f;
  float kd_max = 5.0f;

  constexpr bool Valid() const {
    return p_max > 0.0f && v_max > 0.0f && t_max > 0.0f && kp_max > 0.0f && kd_max > 0.0f;
  }
};

struct MitCommand {
  float position = 0.0f;  // rad
  float velocity = 0.0f;  // rad/s
  float kp = 0.0f;
  float kd = 0.0f;
  float torque = 0.0f;  // N·m 前馈
};

struct MitFeedback {
  std::uint8_t motor_id = 0;  // 数据区 [0] 低 4 位，调用方据此区分共用反馈 ID 的多个电机
  std::uint8_t state = 0;     // 数据区 [0] 高 4 位：0 失能 1 使能 8 超压 9 欠压 A 过流 B MOS 过温
                              //                     C 绕组过温 D 通讯丢失 E 过载
  float position = 0.0f;
  float velocity = 0.0f;
  float torque = 0.0f;
  std::int8_t mos_temp = 0;
  std::int8_t rotor_temp = 0;
};

inline constexpr CanPayload kEnableFrame{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
inline constexpr CanPayload kDisableFrame{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
inline constexpr CanPayload kSetZeroFrame{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
inline constexpr CanPayload kClearErrorFrame{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};

// 指令先限幅到量程（非有限值按 0 处理），再量化；-Max 编码为 0，不会翻转符号。
// 量程无效时返回全零指令帧（零位置、零增益、零力矩），不会给电机施加力。
CanPayload EncodeCommand(const MitCommand& cmd, const MitRange& range);

// Reject known non-feedback and quarantined payloads without changing out.
// 这里不做电机 ID 过滤：共用反馈 ID 的多个电机由调用方按 motor_id 分发。
bool DecodeFeedback(const CanPayload& data, const MitRange& range, MitFeedback& out);

// 小米铁蛋关节在空闲/待机时会在共享反馈 ID 0x006 上以 ~1Hz 广播心跳/签名帧：
//   {motor_id, 0xFE, 0x01, 0x00, 0x4C, 0x59, 0x4A, 0xEF}
// 该帧不是 MIT 运控反馈（若误解码会得到 position=+12.305 rad, velocity=-44.8 rad/s, mos_temp=74°C）。
inline constexpr bool IsXiaomiHeartbeatFrame(const CanPayload& data) {
  return data[1] == 0xFEU && data[2] == 0x01U && data[3] == 0x00U &&
         data[4] == 0x4CU && data[5] == 0x59U && data[6] == 0x4AU && data[7] == 0xEFU;
}

// 实测签名 FE "SETUP" EF。首字节由调用方用于区分电机。
inline constexpr bool IsXiaomiSetupFrame(const CanPayload& data) {
  return data[1] == 0xFEU && data[2] == 0x53U && data[3] == 0x45U &&
         data[4] == 0x54U && data[5] == 0x55U && data[6] == 0x50U && data[7] == 0xEFU;
}

// Candidate only: a synthetic FE MOTOR EF payload reproduces the RF spike.
// Quarantine the exact envelope, never a prefix (nearby MIT values are valid).
inline constexpr bool IsSuspectMotorReply(const CanPayload& d) {
  return d[1] == 0xFE && d[2] == 'M' && d[3] == 'O' && d[4] == 'T' &&
         d[5] == 'O' && d[6] == 'R' && d[7] == 0xEF;
}

struct RejectedHipFrame {
  CanPayload bytes{};
  std::uint32_t ms{}, count{};
  std::uint8_t bus{}, dlc{};
};

// MCU time is quantized to 1 ms. Allow 2 ms of timestamp/transport skew.
// A stale stream needs fresh samples before startup, not extrapolation.
inline bool PlausibleHipStep(const MitRange& range, const MitFeedback& last,
                             const MitFeedback& next, std::uint32_t age_ms) {
  if (age_ms > 120U) return true;
  const float bound = range.v_max * 0.001f * static_cast<float>(age_ms + 2U);
  const float delta = next.position - last.position;
  return delta >= -bound && delta <= bound;
}

// Shared by the ISR and host tests. On failure only the quarantine record changes.
inline bool AcceptHipSample(const CanPayload& bytes, const MitRange& range,
                            std::uint32_t now, std::uint8_t bus, bool seen,
                            MitFeedback& feedback, std::uint32_t& stamp,
                            std::uint32_t& count, RejectedHipFrame& rejected) {
  MitFeedback next{};
  if (!DecodeFeedback(bytes, range, next) ||
      (seen && !PlausibleHipStep(range, feedback, next, now - stamp))) {
    rejected = {bytes, now, rejected.count + 1U, bus, 8U};
    return false;
  }
  feedback = next;
  stamp = now;
  ++count;
  return true;
}

}  // namespace drivers
