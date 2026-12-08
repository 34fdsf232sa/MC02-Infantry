#include "drivers/bmi088_codec.hpp"

#include <cmath>

namespace drivers {
namespace {

constexpr float kStandardGravity = 9.80665f;
constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;

std::int16_t UnpackLe16(std::uint8_t lsb, std::uint8_t msb) {
  const auto u = static_cast<std::uint16_t>(
      (static_cast<std::uint16_t>(msb) << 8) | static_cast<std::uint16_t>(lsb));
  return static_cast<std::int16_t>(u);
}

}  // namespace

bool ImuAxisMap::Valid() const {
  std::array<bool, 3> seen{false, false, false};
  for (std::size_t i = 0; i < 3; ++i) {
    if (axis[i] >= 3u) return false;
    if (seen[axis[i]]) return false;
    seen[axis[i]] = true;
    if (!std::isfinite(sign[i])) return false;
    const float a = std::fabs(sign[i]);
    if (a < 0.99f || a > 1.01f) return false;
  }
  return true;
}

std::array<float, 3> ImuAxisMap::Map(const std::array<float, 3>& sensor_xyz) const {
  if (!Valid()) {
    return sensor_xyz;
  }
  return {
      (sign[0] >= 0.0f ? 1.0f : -1.0f) * sensor_xyz[axis[0]],
      (sign[1] >= 0.0f ? 1.0f : -1.0f) * sensor_xyz[axis[1]],
      (sign[2] >= 0.0f ? 1.0f : -1.0f) * sensor_xyz[axis[2]],
  };
}

ImuRawVec3 DecodeBmi088AccSpiBurst(const std::array<std::uint8_t, 8>& rx) {
  return ImuRawVec3{
      UnpackLe16(rx[2], rx[3]),
      UnpackLe16(rx[4], rx[5]),
      UnpackLe16(rx[6], rx[7]),
  };
}

ImuRawVec3 DecodeBmi088GyroSpiBurst(const std::array<std::uint8_t, 7>& rx) {
  return ImuRawVec3{
      UnpackLe16(rx[1], rx[2]),
      UnpackLe16(rx[3], rx[4]),
      UnpackLe16(rx[5], rx[6]),
  };
}

float Bmi088AccScaleMps2(Bmi088AccRange range) {
  // BMI088 datasheet: scale = 2^(range_reg + 1) * 1.5g / 32768
  float full_g = 24.0f;
  switch (range) {
    case Bmi088AccRange::k3G:
      full_g = 3.0f;
      break;
    case Bmi088AccRange::k6G:
      full_g = 6.0f;
      break;
    case Bmi088AccRange::k12G:
      full_g = 12.0f;
      break;
    case Bmi088AccRange::k24G:
      full_g = 24.0f;
      break;
  }
  return (full_g * kStandardGravity) / 32768.0f;
}

float Bmi088GyroScaleRadPerSec(Bmi088GyroRange range) {
  float full_dps = 2000.0f;
  switch (range) {
    case Bmi088GyroRange::k2000Dps:
      full_dps = 2000.0f;
      break;
    case Bmi088GyroRange::k1000Dps:
      full_dps = 1000.0f;
      break;
    case Bmi088GyroRange::k500Dps:
      full_dps = 500.0f;
      break;
    case Bmi088GyroRange::k250Dps:
      full_dps = 250.0f;
      break;
    case Bmi088GyroRange::k125Dps:
      full_dps = 125.0f;
      break;
  }
  return (full_dps * kDegToRad) / 32768.0f;
}

std::array<float, 3> ScaleBmi088Acc(const ImuRawVec3& raw, Bmi088AccRange range) {
  const float s = Bmi088AccScaleMps2(range);
  return {
      static_cast<float>(raw.x) * s,
      static_cast<float>(raw.y) * s,
      static_cast<float>(raw.z) * s,
  };
}

std::array<float, 3> ScaleBmi088Gyro(const ImuRawVec3& raw,
                                     const std::array<float, 3>& raw_bias,
                                     Bmi088GyroRange range) {
  const float s = Bmi088GyroScaleRadPerSec(range);
  const float bx = std::isfinite(raw_bias[0]) ? raw_bias[0] : 0.0f;
  const float by = std::isfinite(raw_bias[1]) ? raw_bias[1] : 0.0f;
  const float bz = std::isfinite(raw_bias[2]) ? raw_bias[2] : 0.0f;
  return {
      (static_cast<float>(raw.x) - bx) * s,
      (static_cast<float>(raw.y) - by) * s,
      (static_cast<float>(raw.z) - bz) * s,
  };
}

}  // namespace drivers
