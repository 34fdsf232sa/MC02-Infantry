#pragma once

#include "ds5_remote/mc02_receiver.hpp"

namespace ds5_remote::floor {

using Ack = std::array<std::uint8_t, sizeof(ds5_ack_frame_t)>;
using Offsets = std::array<float, 4>;

inline bool ValidArgs(const ds5_app_cmd_frame_t& cmd) {
  if (cmd.arg_u8 > 2) return false;
  for (unsigned i = 0; i < 4; ++i) if (cmd.arg_i16[i] != 0) return false;
  for (unsigned i = 0; i < 3; ++i) if (cmd.arg_f32[i] != 0.0f) return false;
  return true;
}

inline std::uint8_t Status(std::uint32_t detail) {
  if (detail & (DS5_FLOOR_BUSY | DS5_FLOOR_CHANGED)) return DS5_ACK_ERR_ARMED;
  if (detail & DS5_FLOOR_ARGUMENT) return DS5_ACK_ERR_INVALID_ARG;
  if (detail & (0xffU | DS5_FLOOR_IMU | DS5_FLOOR_DEADLINE)) return DS5_ACK_ERR_SENSOR_OFFLINE;
  if (detail & (0xf000U | DS5_FLOOR_MOTION | DS5_FLOOR_SUPPORT)) return DS5_ACK_ERR_NOT_STATIONARY;
  return detail ? DS5_ACK_ERR_UNSUPPORTED : DS5_ACK_OK;
}

inline Ack Encode(std::uint8_t seq, std::uint32_t detail, const Offsets& canonical = {}) {
  std::array<std::int16_t, 4> mrad{};
  if (!detail) {
    for (unsigned i = 0; i < 4; ++i) {
      const float value = canonical[i] * 1000.0f;
      if (!(value >= -32768 && value <= 32767)) {
        detail = DS5_FLOOR_INTERNAL;
        mrad = {};
        break;
      }
      mrad[i] = static_cast<std::int16_t>(std::lround(value));
    }
  }
  return Receiver::EncodeAck(seq, DS5_ACT_ZERO_HIPS_FLOOR, Status(detail), mrad, detail);
}

// Only the serial client has a sequence namespace. CLI uses a separate completion slot.
class Requests {
 public:
  enum class Match { New, Pending, Replay, Conflict, Busy };

  Match Lookup(const ds5_app_cmd_frame_t& cmd, std::uint32_t now, Ack& out) const {
    if (pending_ && current_.seq == cmd.seq)
      return Same(current_, cmd) ? Match::Pending : Match::Conflict;
    if (cached_ && last_.seq == cmd.seq && drivers::SafeElapsedMs(now, terminal_ms_) < 10000U) {
      if (!Same(last_, cmd)) return Match::Conflict;
      out = ack_;
      return Match::Replay;
    }
    return pending_ ? Match::Busy : Match::New;
  }

  void Start(const ds5_app_cmd_frame_t& cmd) {
    pending_ = true;
    current_ = cmd;
  }

  void Finish(const Ack& ack, std::uint32_t now) {
    last_ = current_;
    ack_ = ack;
    terminal_ms_ = now;
    pending_ = false;
    cached_ = true;
  }

 private:
  static bool Same(const ds5_app_cmd_frame_t& a, const ds5_app_cmd_frame_t& b) {
    return std::memcmp(&a, &b, sizeof(a)) == 0;
  }
  ds5_app_cmd_frame_t current_{}, last_{};
  Ack ack_{};
  std::uint32_t terminal_ms_{};
  bool pending_ = false, cached_ = false;
};

}  // namespace ds5_remote::floor
