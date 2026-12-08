#pragma once

// DM-MC02 端无硬件依赖的 DS5 串口流式解包器与超时看门狗（C++20，可直接接入 MC02-Infantry）。

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "ds5_remote/protocol.h"

namespace ds5_remote {

struct RemoteState {
  float lx = 0.0f;  // [-1, 1]
  float ly = 0.0f;  // [-1, 1] 推前为正
  float rx = 0.0f;  // [-1, 1]
  float ry = 0.0f;  // [-1, 1] 推前为正
  float l2 = 0.0f;  // [0, 1]
  float r2 = 0.0f;  // [0, 1]
  std::uint16_t buttons = 0;
  std::uint8_t battery = 0;
  bool bt_connected = false;
  bool enabled = false;  // 链路未超时 && 蓝牙在线 && L1 使能键按住
  bool online = false;   // UART 帧未超时
};

class Receiver {
 public:
  explicit Receiver(std::uint32_t timeout_ms = DS5_REMOTE_TIMEOUT_MS, float deadzone = 0.05f)
      : timeout_ms_(timeout_ms), deadzone_(deadzone) {}

  void FeedBytes(const std::uint8_t* data, std::size_t len, std::uint32_t now_ms) {
    for (std::size_t i = 0; i < len; ++i) {
      FeedByte(data[i], now_ms);
    }
  }

  void FeedByte(std::uint8_t byte, std::uint32_t now_ms) {
    if (idx_ == 0) {
      if (byte == DS5_REMOTE_SOF0) buf_[idx_++] = byte;
      return;
    }
    if (idx_ == 1) {
      if (byte == DS5_REMOTE_SOF1) {
        buf_[idx_++] = byte;
      } else {
        idx_ = (byte == DS5_REMOTE_SOF0) ? 1 : 0;
      }
      return;
    }

    buf_[idx_++] = byte;
    if (idx_ < sizeof(ds5_cmd_frame_t)) return;

    idx_ = 0;
    ds5_cmd_frame_t frame{};
    std::memcpy(&frame, buf_.data(), sizeof(frame));
    const std::uint16_t crc =
        ds5_crc16_ccitt(buf_.data(), sizeof(ds5_cmd_frame_t) - sizeof(std::uint16_t));
    if (frame.msg_type != DS5_MSG_CMD_UP || crc != frame.crc16) {
      ++crc_errors_;
      return;
    }

    last_frame_ = frame;
    last_rx_ms_ = now_ms;
    has_frame_ = true;
    ++valid_frames_;
  }

  RemoteState Snapshot(std::uint32_t now_ms) const {
    RemoteState s{};
    if (!has_frame_ || (now_ms - last_rx_ms_) > timeout_ms_) {
      return s;  // 超时：返回全零且 online=false, enabled=false
    }
    s.online = true;
    s.bt_connected = (last_frame_.flags & DS5_FLAG_BT_CONNECTED) != 0;
    s.enabled = s.bt_connected && ((last_frame_.flags & DS5_FLAG_DEADMAN_EN) != 0);
    s.buttons = last_frame_.buttons;
    s.battery = last_frame_.battery;

    if (!s.bt_connected) return s;

    s.lx = ApplyDeadzone(static_cast<float>(last_frame_.lx) / 512.0f);
    s.ly = ApplyDeadzone(static_cast<float>(last_frame_.ly) / 512.0f);
    s.rx = ApplyDeadzone(static_cast<float>(last_frame_.rx) / 512.0f);
    s.ry = ApplyDeadzone(static_cast<float>(last_frame_.ry) / 512.0f);
    s.l2 = Clamp(static_cast<float>(last_frame_.l2) / 1023.0f, 0.0f, 1.0f);
    s.r2 = Clamp(static_cast<float>(last_frame_.r2) / 1023.0f, 0.0f, 1.0f);
    return s;
  }

  static std::array<std::uint8_t, sizeof(ds5_feedback_frame_t)> EncodeFeedback(
      std::uint8_t seq, std::uint8_t r, std::uint8_t g, std::uint8_t b,
      std::uint8_t rumble_weak = 0, std::uint8_t rumble_strong = 0, std::uint8_t fault_code = 0) {
    ds5_feedback_frame_t fb{};
    fb.sof0 = DS5_REMOTE_SOF0;
    fb.sof1 = DS5_REMOTE_SOF1;
    fb.msg_type = DS5_MSG_FEEDBACK_DOWN;
    fb.seq = seq;
    fb.led_r = r;
    fb.led_g = g;
    fb.led_b = b;
    fb.rumble_weak = rumble_weak;
    fb.rumble_strong = rumble_strong;
    fb.fault_code = fault_code;
    std::array<std::uint8_t, sizeof(ds5_feedback_frame_t)> out{};
    std::memcpy(out.data(), &fb, sizeof(fb));
    const std::uint16_t crc = ds5_crc16_ccitt(out.data(), sizeof(fb) - sizeof(std::uint16_t));
    std::memcpy(out.data() + sizeof(fb) - sizeof(std::uint16_t), &crc, sizeof(crc));
    return out;
  }

  std::uint32_t ValidFrames() const { return valid_frames_; }
  std::uint32_t CrcErrors() const { return crc_errors_; }

 private:
  static float Clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

  float ApplyDeadzone(float v) const {
    v = Clamp(v, -1.0f, 1.0f);
    const float a = std::fabs(v);
    if (a <= deadzone_) return 0.0f;
    const float scaled = (a - deadzone_) / (1.0f - deadzone_);
    return v < 0.0f ? -scaled : scaled;
  }

  std::uint32_t timeout_ms_;
  float deadzone_;
  std::array<std::uint8_t, sizeof(ds5_cmd_frame_t)> buf_{};
  std::size_t idx_ = 0;
  ds5_cmd_frame_t last_frame_{};
  std::uint32_t last_rx_ms_ = 0;
  bool has_frame_ = false;
  std::uint32_t valid_frames_ = 0;
  std::uint32_t crc_errors_ = 0;
};

}  // namespace ds5_remote
