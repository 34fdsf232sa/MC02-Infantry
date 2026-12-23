#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <string_view>
#include "control/rl_chassis_controller.hpp"
#include "drivers/chassis_safety_gate.hpp"

namespace mc02_rl {

inline bool NonDrivingDiagnostic(std::string_view command, std::string_view first,
                                 std::string_view second) {
  return command == "send0" || command == "dmscan" || (command == "ht" && second == "ping") ||
         (command == "mi" && first != "home" && second == "ping") ||
         (command == "dm" && (second == "status" || second == "dis" || second == "clear"));
}

// Four hips share CAN2. Idle queries rotate every 8 ms, powered queries every 2 ms.
inline constexpr std::uint32_t kIdleAgeMs = 48, kRunAgeMs = 20;
using HipCounts = std::array<std::uint32_t, 4>;
using HipRoutes = std::array<std::uint8_t, 4>;

class StartWindow {
 public:
  static constexpr unsigned kRounds = 3;
  void Reset() { rounds_ = 0; }
  unsigned Rounds() const { return rounds_; }
  bool Ready(std::uint32_t now, std::uint32_t version) const {
    return rounds_ >= kRounds && version == version_ &&
           drivers::SafeElapsedMs(now, tick_) <= 6U &&
           drivers::SafeElapsedMs(now, round_time_) <= kIdleAgeMs;
  }

  // Count a round only when all four accepted MIT counters have advanced.
  // A heartbeat or a repeated read of the same sample cannot qualify a start.
  void Observe(std::uint32_t now, std::uint32_t version, const HipCounts& counts,
               const HipRoutes& buses, const std::array<float, 4>& q, bool valid) {
    if (!valid) { Reset(); return; }
    if (rounds_ && (version_ != version || buses_ != buses ||
                    drivers::SafeElapsedMs(now, tick_) > 6U ||
                    drivers::SafeElapsedMs(now, round_time_) > kIdleAgeMs)) Reset();
    tick_ = now;
    bool advanced = true;
    for (unsigned i = 0; i < 4; ++i) {
      if (counts[i] == counts_[i]) advanced = false;
      if (std::fabs(q[i] - reference_[i]) > 0.02f) Reset();
    }
    if (!rounds_ || advanced) {
      if (!rounds_ || rounds_ == kRounds) reference_ = q;
      if (rounds_ < kRounds) ++rounds_;
      counts_ = counts;
      buses_ = buses;
      round_time_ = now;
      version_ = version;
    }
  }
 private:
  unsigned rounds_{};
  std::uint32_t version_{}, tick_{}, round_time_{};
  HipCounts counts_{};
  HipRoutes buses_{};
  std::array<float, 4> reference_{};
};

inline void ApplyFeedbackAges(control::RlChassisState& state,
                              const std::array<std::uint8_t, 7>& ages, bool in_control) {
  for (unsigned k = 0; k < 4; ++k)
    if (ages[k] > (in_control ? kRunAgeMs : kIdleAgeMs)) state.hips_online = false;
  if (ages[4] > kRunAgeMs || ages[5] > kRunAgeMs) state.wheels_online = false;
  if (ages[6] > kRunAgeMs) state.imu_online = false;
}

// MCU cycle snapshots only. No formatting, heap traffic or blocking I/O on the servo task.
struct ServoTrace {
  std::uint32_t us, period_us, tick;
  std::array<float, 4> q, dq, target;
  std::array<std::int16_t, 4> hip_mnm;
  std::array<std::int16_t, 2> wheel_centirad_s;
  std::array<float, 6> action;
  control::ControlTerms terms;
  std::array<float, 4> hip_command;
  std::array<float, 2> wheel_command;
  std::int16_t up_z_1e4, gyro_y_mrad_s;
  std::array<std::int16_t, 2> wheel_current;
  std::array<std::uint8_t, 7> ages;  // hip[4], wheel[2], IMU, ms, 255 = missing/saturated
  std::uint8_t sent_hips, rejected, flags;
  control::RlMode mode;
  control::RlFault fault;
};

static_assert(sizeof(ServoTrace) == 200, "Update tools/decode_servo_trace.py with trace schema");

template <unsigned N>
class TraceIndex {
 public:
  unsigned Push() {
    const auto i = next_;
    next_ = (next_ + 1) % N;
    if (size_ < N) ++size_;
    return i;
  }
  unsigned Size() const { return size_; }
  unsigned At(unsigned i) const { return (next_ + N - size_ + i) % N; }
 private:
  unsigned next_{}, size_{};
};

}  // namespace mc02_rl
