#pragma once
#include "ds5_remote/mc02_receiver.hpp"

namespace ds5_remote {
// Tag identifies the P2 V1 check contract, not an ELF digest or an arm token.
struct StandPreflight {
  static constexpr std::int16_t kTag = 0x5102;
  static std::uint32_t Nonce(const ds5_app_cmd_frame_t& cmd) {
    return std::uint16_t(cmd.arg_i16[0]) | (std::uint32_t(std::uint16_t(cmd.arg_i16[1])) << 16);
  }
  static bool Valid(const ds5_app_cmd_frame_t& cmd) {
    // Only nonce bytes may be nonzero in the payload. Reject NaN and negative zero too.
    const auto* bytes = reinterpret_cast<const unsigned char*>(&cmd);
    for (unsigned i = 10; i < 26; ++i) if (bytes[i]) return false;
    return cmd.cmd_id == DS5_ACT_STAND_PREFLIGHT && cmd.arg_u8 == 1 && Nonce(cmd) != 0;
  }
  static auto Encode(const ds5_app_cmd_frame_t& cmd, bool busy, bool p2,
                     std::uint8_t fault, std::uint32_t config) {
    if (!Valid(cmd)) return Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
    const auto status = busy ? DS5_ACK_ERR_ARMED : !p2 ? DS5_ACK_ERR_UNSUPPORTED :
                        fault ? DS5_ACK_ERR_NOT_STATIONARY : DS5_ACK_OK;
    return Receiver::EncodeAck(cmd.seq, cmd.cmd_id, status,
        {static_cast<std::int16_t>(fault), kTag, static_cast<std::int16_t>(config),
         static_cast<std::int16_t>(config >> 16)}, Nonce(cmd));
  }
};
}  // namespace ds5_remote
