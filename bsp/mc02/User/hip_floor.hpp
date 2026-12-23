#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include "control/hip_floor_geometry.hpp"
#include "drivers/mit_motor.hpp"
#include "ds5_remote/hip_floor_protocol.hpp"

namespace mc02_rl::floor {

using ds5_remote::floor::Offsets;
using Vec3 = std::array<float, 3>;
using Counts = std::array<std::uint32_t, 4>;
using Routes = std::array<std::uint8_t, 4>;

struct Sample {
  drivers::MitFeedback fb{};
  std::uint32_t ms{}, count{};
  std::uint8_t bus{};
  bool seen{};
};

struct Reference {
  control::hip_floor::Plane plane{};
  std::array<double, 2> x{};
  bool witnessed = false;  // independent x on both sides AND contact witnesses
  bool bad_support = false;
  bool commissioned = false;
  Routes buses{};
  bool signs_verified = false;
  bool wrapping = false;
  double uncertainty_rad = 0;  // worst-case contribution external to the capture
};

inline std::uint32_t CheckImu(bool online, const Vec3& gyro, const Vec3& acc,
                              const Vec3& up, const control::hip_floor::Plane& plane) {
  const auto norm = [](const Vec3& v) {
    return std::sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
  };
  const float g = norm(gyro), a = norm(acc), u = norm(up);
  if (!online || !std::isfinite(g) || !std::isfinite(a) || !std::isfinite(u) || u <= 0)
    return DS5_FLOOR_IMU;
  const auto [nx, ny, nz] = plane.normal;
  const double alignment = (nx*up[0] + ny*up[1] + nz*up[2])/u;
  if (g > 0.03f || std::abs(a-9.81f) > 0.5f || alignment < 0.9993908270190958)
    return DS5_FLOOR_MOTION;
  return 0;
}

struct Result {
  std::uint32_t detail{};
  Offsets canonical{}, effective{};
};

inline Result Solve(const Reference& ref, const Offsets& median, const Offsets& trusted,
                    const Offsets& signs, const Offsets& spread) {
  using namespace control::hip_floor;
  Result result{};
  auto& detail = result.detail;
  if (!ref.commissioned) detail |= DS5_FLOOR_MAP;
  if (ref.bad_support || !ref.plane.Valid()) detail |= DS5_FLOOR_SUPPORT;
  if (!ref.witnessed) {
    detail |= DS5_FLOOR_REFERENCE;
    // Even without x, the closest possible turn must fit the joint guard
    // plus the complete offset budget. This rejects the RR -1.756 rad case.
    for (unsigned i = 0; i < 4; ++i) {
      const double delta = std::remainder(median[i]-trusted[i], 2*std::numbers::pi);
      if (std::abs(delta) > 0.80 + 0.010) detail |= DS5_FLOOR_TURN(i);
    }
  }
  if (ref.commissioned && !ref.signs_verified) detail |= DS5_FLOOR_SIGN;
  if (detail & (DS5_FLOOR_REFERENCE | DS5_FLOOR_SUPPORT)) return result;

  for (unsigned side = 0; side < 2; ++side) {
    Angles hip{};
    if (!Inverse(side == 0 ? kLeft : kRight, ref.plane.Wheel(side == 0, ref.x[side]), hip) ||
        !(std::abs(hip.front) < 0.80 && std::abs(hip.rear) < 0.80 &&
          hip.front-hip.rear > -1.16 && hip.front-hip.rear < 1.06)) {
      detail |= DS5_FLOOR_CLOSURE;
      continue;
    }
    for (unsigned i = 2*side; i < 2*side+2; ++i) {
      if (std::abs(signs[i]) != 1) {
        detail |= DS5_FLOOR_SIGN;
        continue;
      }
      const double q = (i % 2 == 0) ? hip.front : hip.rear;
      constexpr double turn = 2*std::numbers::pi;
      const double d = median[i] - signs[i]*q - trusted[i];
      const double shift = ref.wrapping ? turn*std::round(d/turn) : 0;
      const double residual = d-shift;
      if (!(std::abs(residual) <= 0.010)) detail |= DS5_FLOOR_TURN(i);
      if (!(ref.uncertainty_rad >= 0 && ref.uncertainty_rad + spread[i] +
            std::abs(residual) <= 0.010)) detail |= DS5_FLOOR_CLOSURE;
      result.canonical[i] = static_cast<float>(trusted[i] + residual);
      result.effective[i] = static_cast<float>(trusted[i] + residual + shift);
    }
  }
  return result;
}

// No CAN or Flash operations. Consume only coherent post-reservation snapshots.
// Track excursions even between the five rounds selected for the median.
class Capture {
 public:
  void Begin(std::uint32_t now, Counts baseline) {
    *this = Capture{};
    start_ = now;
    consumed_ = baseline;
  }

  bool Step(std::uint32_t now, const std::array<Sample, 4>& samples, const Routes& ids,
            const drivers::MitRange& range, const Reference& ref, std::uint32_t imu_detail) {
    detail |= imu_detail;
    // MIT velocity is 12-bit. Truncation can move an in-limit negative
    // velocity outward by one LSB (e.g. -0.05 -> -0.05495 at +/-45 rad/s).
    // Allow only that encoding uncertainty, with position spread checked below.
    const float velocity_limit = 0.05f + 2.0f * range.v_max / 4095.0f;
    std::uint32_t missing = 0, oldest = 0, newest = 121;
    bool complete = true;
    for (unsigned i = 0; i < 4; ++i) {
      const auto& s = samples[i];
      const auto age = drivers::SafeElapsedMs(now, s.ms);
      if (!s.seen || age > 120 || static_cast<std::int32_t>(s.ms-start_) <= 0) {
        missing |= DS5_FLOOR_MISSING(i);
        continue;
      }
      const auto& fb = s.fb;
      if (fb.motor_id != ids[i] || s.bus >= 3 || (ref.commissioned && s.bus != ref.buses[i]) ||
          (seen_[i] && s.bus != bus_[i])) detail |= DS5_FLOOR_IDENTITY;
      if (fb.state != 0 || !(std::abs(fb.position) <= range.p_max &&
          std::abs(fb.velocity) <= range.v_max && std::abs(fb.torque) <= range.t_max)) {
        detail |= DS5_FLOOR_INVALID(i);
        complete = false;
        continue;
      }
      if (!seen_[i]) {
        min_[i] = max_[i] = fb.position;
        bus_[i] = s.bus;
        seen_[i] = true;
      }
      min_[i] = std::min(min_[i], fb.position);
      max_[i] = std::max(max_[i], fb.position);
      spread[i] = max_[i]-min_[i];
      if (spread[i] > std::numbers::pi_v<float>) detail |= DS5_FLOOR_TURN(i);
      if (spread[i] > 0.004f || std::abs(fb.velocity) > velocity_limit)
        detail |= DS5_FLOOR_UNSTABLE(i);
      if (consumed_[i] == s.count) complete = false;
      oldest = std::max(oldest, age);
      newest = std::min(newest, age);
    }

    const auto elapsed = drivers::SafeElapsedMs(now, start_);
    // The last round's oldest frame must follow the first round's newest
    // by 400 ms. Do not require a particular cadence in between.
    const auto span = static_cast<std::int32_t>(now-oldest-first_);
    if (elapsed <= 2000 && !missing && complete && oldest-newest <= 40 &&
        (rounds_ < 4 || span >= 400)) {
      if (!rounds_) first_ = now-newest;
      for (unsigned i = 0; i < 4; ++i) {
        positions_[i][rounds_] = samples[i].fb.position;
        consumed_[i] = samples[i].count;
      }
      if (++rounds_ == 5) {
        for (unsigned i = 0; i < 4; ++i) {
          auto& row = positions_[i];
          std::sort(row.begin(), row.end());
          median[i] = row[2];
        }
        return true;
      }
    }
    if (elapsed < 2000) return false;
    detail |= missing | DS5_FLOOR_DEADLINE;
    return true;
  }

  // No HZC1 storage is reserved in the current linker map. Incomplete
  // acquisition has no median and must not generate synthetic turn errors.
  Result Finish(std::uint8_t op, const Reference& ref, const Offsets& trusted,
                const Offsets& signs, std::uint32_t aborted = 0) const {
    if (op == 2) return {DS5_FLOOR_NO_RECORD};
    Result out{};
    if (rounds_ == 5) {
      out = Solve(ref, median, trusted, signs, spread);
    } else {
      if (!ref.witnessed) out.detail |= DS5_FLOOR_REFERENCE;
      if (!ref.commissioned) out.detail |= DS5_FLOOR_MAP;
      if (ref.bad_support || !ref.plane.Valid()) out.detail |= DS5_FLOOR_SUPPORT;
      if (!aborted && !(detail & DS5_FLOOR_DEADLINE)) out.detail |= DS5_FLOOR_INTERNAL;
    }
    out.detail |= detail | aborted;
    if (op == 1) out.detail |= DS5_FLOOR_NO_RECORD;
    return out;
  }

  std::uint32_t detail{};
  Offsets median{}, spread{};

 private:
  std::array<std::array<float, 5>, 4> positions_{};
  std::array<bool, 4> seen_{};
  Offsets min_{}, max_{};
  Routes bus_{};
  Counts consumed_{};
  std::uint32_t start_{}, first_{}, rounds_{};
};

}  // namespace mc02_rl::floor
