#include "drivers/dji_motor.hpp"

#include <cmath>

namespace drivers {
namespace {

constexpr float kTwoPiOver60 = 2.0f * 3.14159265358979323846f / 60.0f;

std::int16_t ClampCount(int value, std::int16_t limit) {
  const int lim = limit > 0 ? static_cast<int>(limit) : 0;
  if (value > lim) return static_cast<std::int16_t>(lim);
  if (value < -lim) return static_cast<std::int16_t>(-lim);
  return static_cast<std::int16_t>(value);
}

}  // namespace

std::uint32_t DjiTxIdForEsc(std::uint8_t esc_id) {
  if (esc_id >= 1u && esc_id <= 4u) return kDjiGroup1TxId;
  if (esc_id >= 5u && esc_id <= 8u) return kDjiGroup2TxId;
  return 0u;
}

std::size_t DjiSlotIndexForEsc(std::uint8_t esc_id) {
  if (esc_id >= 1u && esc_id <= 4u) return static_cast<std::size_t>(esc_id - 1u);
  if (esc_id >= 5u && esc_id <= 8u) return static_cast<std::size_t>(esc_id - 5u);
  return 0xFFu;
}

CanPayload EncodeDjiCurrentFrame(const std::array<std::int16_t, 4>& currents,
                                 std::int16_t max_count) {
  const std::int16_t lim =
      (max_count > 0 && max_count <= kC620MaxCurrentCount) ? max_count : kC620MaxCurrentCount;
  CanPayload out{};
  for (std::size_t i = 0; i < 4; ++i) {
    const std::int16_t c = ClampCount(static_cast<int>(currents[i]), lim);
    const auto u = static_cast<std::uint16_t>(c);
    out[2u * i] = static_cast<std::uint8_t>((u >> 8) & 0xFFu);
    out[2u * i + 1u] = static_cast<std::uint8_t>(u & 0xFFu);
  }
  return out;
}

CanPayload EncodeDjiSingleCurrentFrame(std::uint8_t esc_id, std::int16_t current,
                                       std::int16_t max_count) {
  std::array<std::int16_t, 4> currents{};
  const std::size_t slot = DjiSlotIndexForEsc(esc_id);
  if (slot < 4u) {
    currents[slot] = current;
  }
  return EncodeDjiCurrentFrame(currents, max_count);
}

bool DecodeDjiFeedback(std::uint32_t can_id, bool extended, const CanPayload& data,
                       DjiFeedback& out) {
  if (extended || can_id < 0x201u || can_id > 0x208u) {
    return false;
  }
  const auto ecd = static_cast<std::uint16_t>(
      (static_cast<std::uint16_t>(data[0]) << 8) | static_cast<std::uint16_t>(data[1]));
  const auto rpm_u = static_cast<std::uint16_t>(
      (static_cast<std::uint16_t>(data[2]) << 8) | static_cast<std::uint16_t>(data[3]));
  const auto cur_u = static_cast<std::uint16_t>(
      (static_cast<std::uint16_t>(data[4]) << 8) | static_cast<std::uint16_t>(data[5]));

  out.esc_id = static_cast<std::uint8_t>(can_id - kDjiRxBaseId);
  out.ecd = ecd;
  out.rpm = static_cast<std::int16_t>(rpm_u);
  out.raw_current = static_cast<std::int16_t>(cur_u);
  out.temperature_c = data[6];
  return true;
}

float WheelRadPerSecFromRpm(std::int16_t motor_rpm, float gear_ratio) {
  if (!std::isfinite(gear_ratio) || gear_ratio <= 0.0f) {
    return 0.0f;
  }
  return (static_cast<float>(motor_rpm) * kTwoPiOver60) / gear_ratio;
}

std::int16_t WheelTorqueToC620Current(float wheel_torque_nm, float max_wheel_torque_nm,
                                      std::int16_t max_count) {
  if (!std::isfinite(wheel_torque_nm) || !std::isfinite(max_wheel_torque_nm) ||
      max_wheel_torque_nm <= 0.0f || max_count <= 0) {
    return 0;
  }
  const std::int16_t lim =
      max_count <= kC620MaxCurrentCount ? max_count : kC620MaxCurrentCount;
  float ratio = wheel_torque_nm / max_wheel_torque_nm;
  if (ratio > 1.0f) ratio = 1.0f;
  if (ratio < -1.0f) ratio = -1.0f;
  const float scaled = ratio * static_cast<float>(kC620MaxCurrentCount);
  const int rounded = static_cast<int>(std::lround(scaled));
  return ClampCount(rounded, lim);
}

}  // namespace drivers
