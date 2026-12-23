#pragma once

// DJI C620 / P630 / C610 电调 CAN 协议编解码与轮腿驱动轮（M3508 + 定制行星减速箱）物理量换算。
// 纯函数，无硬件依赖，可在主机上单测。

#include <array>
#include <cstdint>

#include "drivers/mit_motor.hpp"

namespace drivers {

inline constexpr std::uint32_t kDjiGroup1TxId = 0x200u;  // 电调 ID 1..4
inline constexpr std::uint32_t kDjiGroup2TxId = 0x1FFu;  // 电调 ID 5..8
inline constexpr std::uint32_t kDjiRxBaseId = 0x200u;    // 反馈帧 0x201..0x208

inline constexpr std::int16_t kC620MaxCurrentCount = 16384;
inline constexpr float kC620MaxCurrentAmp = 20.0f;
inline constexpr std::int16_t kC610MaxCurrentCount = 10000;
inline constexpr float kC610MaxCurrentAmp = 10.0f;
inline constexpr std::uint8_t kM2006AuxEscId = 5u;

// MC02-Infantry-RL 训练环境标定的轮端物理参数（M3508 + 15.8:1 行星减速箱，C620 ±20 A）：
//   轮端堵转峰值力矩 = 4.1633 N·m（对应 20 A / 16384 counts）
//   轮端空载最高角速度 = 61.35 rad/s
inline constexpr float kM3508WheelDefaultGearRatio = 15.8f;
inline constexpr float kM3508WheelMaxTorqueNm = 4.1633f;

struct DjiFeedback {
  std::uint8_t esc_id = 0;        // 1..8 (can_id - 0x200)
  std::uint16_t ecd = 0;          // 转子机械角 0..8191
  std::int16_t rpm = 0;           // 转子转速 (rpm)
  std::int16_t raw_current = 0;   // 反馈转矩电流原始计数
  std::uint8_t temperature_c = 0; // 电调/电机温度 (°C)
};

// 返回电调 ID (1..8) 对应的发送帧标准 ID：1..4 -> 0x200，5..8 -> 0x1FF，其余返回 0。
std::uint32_t DjiTxIdForEsc(std::uint8_t esc_id);

// 返回电调 ID (1..8) 在对应 8 字节发送帧中的槽位下标 (0..3)；非法 ID 返回 0xFF。
std::size_t DjiSlotIndexForEsc(std::uint8_t esc_id);

// 打包 4 路电调电流指令（0x200 对应 ID 1..4，0x1FF 对应 ID 5..8）。
// 每路限幅到 [-max_count, +max_count]（默认 ±16384）。
CanPayload EncodeDjiCurrentFrame(const std::array<std::int16_t, 4>& currents,
                                 std::int16_t max_count = kC620MaxCurrentCount);

// 打包单路电调电流指令到对应组帧槽位，其余槽位填 0；非法 ID 返回全零帧。
CanPayload EncodeDjiSingleCurrentFrame(std::uint8_t esc_id, std::int16_t current,
                                       std::int16_t max_count = kC620MaxCurrentCount);

// 解码 0x201..0x208 标准反馈帧；扩展帧或 ID 不在范围内返回 false，out 不变。
bool DecodeDjiFeedback(std::uint32_t can_id, bool extended, const CanPayload& data,
                       DjiFeedback& out);

// M3508 转子转速 (rpm) -> 轮端输出轴角速度 (rad/s)。
// gear_ratio <= 0 时返回 0。
float WheelRadPerSecFromRpm(std::int16_t motor_rpm,
                            float gear_ratio = kM3508WheelDefaultGearRatio);

// 轮端输出轴期望力矩 (N·m) -> C620 电流指令计数 [-max_count, +max_count]。
// 非有限值或 max_wheel_torque_nm <= 0 时返回 0。
std::int16_t WheelTorqueToC620Current(float wheel_torque_nm,
                                      float max_wheel_torque_nm = kM3508WheelMaxTorqueNm,
                                      std::int16_t max_count = kC620MaxCurrentCount);

}  // namespace drivers
