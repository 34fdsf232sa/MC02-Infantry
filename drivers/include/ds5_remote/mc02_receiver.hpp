#pragma once

// DM-MC02 端无硬件依赖的 DS5 串口多帧流式解包器、命令队列与超时看门狗（C++20，可直接接入 MC02-Infantry）。
// 同时支持：
//   - 0x01 (ds5_cmd_frame_t, 20 B, 100 Hz 手柄控制流)
//   - 0x02 (ds5_app_cmd_frame_t, 28 B, Android -> Pico -> MC02 校准/参数/控制命令)
//   - 0x81 / 0x82 / 0x83 下行帧打包辅助函数
//   - 坏字节/CRC 失步时自动在窗口内滑动重同步，绝不漏吞紧随其后的合法帧

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "drivers/chassis_safety_gate.hpp"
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
  std::uint32_t cmd_frame_count = 0;  // 仅统计有效 0x01 手柄控制帧序列数
};

class Receiver {
 public:
  static constexpr std::size_t kAppCmdQueueCapacity = 8;

  explicit Receiver(std::uint32_t timeout_ms = DS5_REMOTE_TIMEOUT_MS, float deadzone = 0.05f)
      : timeout_ms_(timeout_ms), deadzone_(deadzone) {}

  void FeedBytes(const std::uint8_t* data, std::size_t len, std::uint32_t now_ms) {
    if (data == nullptr) return;
    for (std::size_t i = 0; i < len; ++i) {
      FeedByte(data[i], now_ms);
    }
  }

  void FeedByte(std::uint8_t byte, std::uint32_t now_ms) {
    if (len_ == 0) {
      if (byte == DS5_REMOTE_SOF0) {
        buf_[len_++] = byte;
      }
      return;
    }
    if (len_ == 1) {
      if (byte == DS5_REMOTE_SOF1) {
        buf_[len_++] = byte;
      } else if (byte == DS5_REMOTE_SOF0) {
        buf_[0] = DS5_REMOTE_SOF0;
        len_ = 1;
      } else {
        len_ = 0;
      }
      return;
    }

    if (len_ < buf_.size()) {
      buf_[len_++] = byte;
    } else {
      ++crc_errors_;
      ResyncFromOffset(1);
    }

    ProcessBufferedFrames(now_ms);
  }

  RemoteState Snapshot(std::uint32_t now_ms) const {
    RemoteState s{};
    s.cmd_frame_count = valid_cmd_frames_;
    if (!has_frame_ || drivers::SafeElapsedMs(now_ms, last_rx_ms_) > timeout_ms_) {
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

  bool PopEmergencyStop(ds5_app_cmd_frame_t& out) {
    if (!stop_pending_) return false;
    out = stop_cmd_;
    stop_pending_ = false;
    return true;
  }

  bool PopAppCommand(ds5_app_cmd_frame_t& out) {
    if (PopEmergencyStop(out)) return true;
    if (cmd_q_count_ == 0) {
      if (preflight_pending_) {
        out = preflight_cmd_;
        preflight_pending_ = false;
        return true;
      }
      return false;
    }
    out = cmd_queue_[cmd_q_head_];
    cmd_q_head_ = (cmd_q_head_ + 1U) % kAppCmdQueueCapacity;
    --cmd_q_count_;
    return true;
  }

  std::size_t PendingAppCommands() const { return cmd_q_count_ + stop_pending_ + preflight_pending_; }

  static std::array<std::uint8_t, sizeof(ds5_cli_rx_frame_t)> EncodeCliRx(
      std::uint8_t seq, const std::uint8_t* data, std::size_t len) {
    ds5_cli_rx_frame_t f{};
    f.sof0 = DS5_REMOTE_SOF0;
    f.sof1 = DS5_REMOTE_SOF1;
    f.msg_type = DS5_MSG_CLI_RX_DOWN;
    f.seq = seq;
    const std::size_t clamped = len > DS5_CLI_RX_CHUNK_BYTES ? DS5_CLI_RX_CHUNK_BYTES : len;
    f.len = static_cast<std::uint8_t>(clamped);
    if (data != nullptr && clamped > 0) {
      std::memcpy(f.data, data, clamped);
    }
    std::array<std::uint8_t, sizeof(ds5_cli_rx_frame_t)> out{};
    std::memcpy(out.data(), &f, sizeof(f));
    const std::uint16_t crc = ds5_crc16_ccitt(out.data(), sizeof(f) - sizeof(std::uint16_t));
    std::memcpy(out.data() + sizeof(f) - sizeof(std::uint16_t), &crc, sizeof(crc));
    return out;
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

  static std::array<std::uint8_t, sizeof(ds5_app_cmd_frame_t)> EncodeAppCommand(
      std::uint8_t seq, std::uint8_t cmd_id, std::uint8_t arg_u8 = 0,
      const std::array<std::int16_t, 4>& arg_i16 = {0, 0, 0, 0},
      const std::array<float, 3>& arg_f32 = {0.0f, 0.0f, 0.0f}) {
    ds5_app_cmd_frame_t cmd{};
    cmd.sof0 = DS5_REMOTE_SOF0;
    cmd.sof1 = DS5_REMOTE_SOF1;
    cmd.msg_type = DS5_MSG_APP_CMD_UP;
    cmd.seq = seq;
    cmd.cmd_id = cmd_id;
    cmd.arg_u8 = arg_u8;
    for (std::size_t i = 0; i < 4; ++i) cmd.arg_i16[i] = arg_i16[i];
    for (std::size_t i = 0; i < 3; ++i) cmd.arg_f32[i] = arg_f32[i];
    std::array<std::uint8_t, sizeof(ds5_app_cmd_frame_t)> out{};
    std::memcpy(out.data(), &cmd, sizeof(cmd));
    const std::uint16_t crc = ds5_crc16_ccitt(out.data(), sizeof(cmd) - sizeof(std::uint16_t));
    std::memcpy(out.data() + sizeof(cmd) - sizeof(std::uint16_t), &crc, sizeof(crc));
    return out;
  }

  static std::array<std::uint8_t, sizeof(ds5_ack_frame_t)> EncodeAck(
      std::uint8_t seq, std::uint8_t cmd_id, std::uint8_t status,
      const std::array<std::int16_t, 4>& result_i16 = {0, 0, 0, 0},
      std::uint32_t detail_u32 = 0) {
    ds5_ack_frame_t ack{};
    ack.sof0 = DS5_REMOTE_SOF0;
    ack.sof1 = DS5_REMOTE_SOF1;
    ack.msg_type = DS5_MSG_ACK_DOWN;
    ack.seq = seq;
    ack.cmd_id = cmd_id;
    ack.status = status;
    for (std::size_t i = 0; i < 4; ++i) ack.result_i16[i] = result_i16[i];
    ack.detail_u32 = detail_u32;
    ack.reserved_u32 = 0;
    std::array<std::uint8_t, sizeof(ds5_ack_frame_t)> out{};
    std::memcpy(out.data(), &ack, sizeof(ack));
    const std::uint16_t crc = ds5_crc16_ccitt(out.data(), sizeof(ack) - sizeof(std::uint16_t));
    std::memcpy(out.data() + sizeof(ack) - sizeof(std::uint16_t), &crc, sizeof(crc));
    return out;
  }

  static std::array<std::uint8_t, sizeof(ds5_telemetry_frame_t)> FinalizeTelemetry(
      ds5_telemetry_frame_t& tlm, std::uint8_t seq) {
    tlm.sof0 = DS5_REMOTE_SOF0;
    tlm.sof1 = DS5_REMOTE_SOF1;
    tlm.msg_type = DS5_MSG_TELEMETRY_DOWN;
    tlm.seq = seq;
    std::array<std::uint8_t, sizeof(ds5_telemetry_frame_t)> out{};
    std::memcpy(out.data(), &tlm, sizeof(tlm));
    const std::uint16_t crc = ds5_crc16_ccitt(out.data(), sizeof(tlm) - sizeof(std::uint16_t));
    tlm.crc16 = crc;
    std::memcpy(out.data() + sizeof(tlm) - sizeof(std::uint16_t), &crc, sizeof(crc));
    return out;
  }

  std::uint32_t ValidFrames() const { return valid_frames_; }
  std::uint32_t ValidAppCommands() const { return valid_app_cmds_; }
  std::uint32_t DroppedAppCommands() const { return dropped_app_cmds_; }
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

  static bool IsAcceptedUpstreamType(std::uint8_t msg_type) {
    return msg_type == DS5_MSG_CMD_UP || msg_type == DS5_MSG_APP_CMD_UP;
  }

  void ShiftLeft(std::size_t offset) {
    if (offset >= len_) {
      len_ = 0;
      return;
    }
    const std::size_t rem = len_ - offset;
    std::memmove(buf_.data(), buf_.data() + offset, rem);
    len_ = rem;
  }

  void ResyncFromOffset(std::size_t start) {
    for (std::size_t pos = start; pos < len_; ++pos) {
      if (buf_[pos] != DS5_REMOTE_SOF0) continue;
      if ((pos + 1U) < len_ && buf_[pos + 1U] != DS5_REMOTE_SOF1) continue;
      ShiftLeft(pos);
      return;
    }
    len_ = 0;
  }

  static bool IsRunControl(const ds5_app_cmd_frame_t& cmd) {
    // ARM(0) also clears the emergency latch. Never replay an old release.
    return cmd.cmd_id == DS5_ACT_ARM_TELEOP || cmd.cmd_id == DS5_ACT_TIMED_RUN;
  }

  void PushAppCmd(const ds5_app_cmd_frame_t& cmd) {
    // Keep one low-priority query outside the command FIFO. Never evict control frames.
    if (cmd.cmd_id == DS5_ACT_STAND_PREFLIGHT) {
      if (stop_pending_ || preflight_pending_) ++dropped_app_cmds_;
      if (!stop_pending_) { preflight_cmd_ = cmd; preflight_pending_ = true; }
      return;
    }
    if (cmd.cmd_id == DS5_ACT_EMERGENCY_STOP) {
      if (preflight_pending_) { ++dropped_app_cmds_; preflight_pending_ = false; }
      // Coalesce a burst into one stop, retaining the latest request for its ACK.
      if (stop_pending_) ++dropped_app_cmds_;
      stop_cmd_ = cmd;
      stop_pending_ = true;
      std::size_t kept = 0;
      for (std::size_t i = 0; i < cmd_q_count_; ++i) {
        const auto& queued = cmd_queue_[(cmd_q_head_ + i) % kAppCmdQueueCapacity];
        if (IsRunControl(queued)) {
          ++dropped_app_cmds_;
        } else {
          cmd_queue_[(cmd_q_head_ + kept++) % kAppCmdQueueCapacity] = queued;
        }
      }
      cmd_q_count_ = kept;
      return;
    }
    if (stop_pending_ && IsRunControl(cmd)) {
      ++dropped_app_cmds_;
      return;
    }
    if (cmd_q_count_ == kAppCmdQueueCapacity) {
      cmd_q_head_ = (cmd_q_head_ + 1U) % kAppCmdQueueCapacity;
      --cmd_q_count_;
      ++dropped_app_cmds_;
    }
    const std::size_t tail = (cmd_q_head_ + cmd_q_count_) % kAppCmdQueueCapacity;
    cmd_queue_[tail] = cmd;
    ++cmd_q_count_;
  }

  void ProcessBufferedFrames(std::uint32_t now_ms) {
    while (len_ >= 3U) {
      const std::uint8_t msg_type = buf_[2];
      const std::size_t expected = ds5_expected_frame_size(msg_type);
      if (!IsAcceptedUpstreamType(msg_type) || expected == 0U || expected > buf_.size()) {
        ++crc_errors_;
        ResyncFromOffset(1);
        continue;
      }
      if (len_ < expected) {
        return;
      }

      std::uint16_t wire_crc = 0;
      std::memcpy(&wire_crc, buf_.data() + expected - sizeof(std::uint16_t), sizeof(wire_crc));
      const std::uint16_t calc_crc =
          ds5_crc16_ccitt(buf_.data(), expected - sizeof(std::uint16_t));
      if (wire_crc != calc_crc) {
        ++crc_errors_;
        ResyncFromOffset(1);
        continue;
      }

      if (msg_type == DS5_MSG_CMD_UP) {
        std::memcpy(&last_frame_, buf_.data(), sizeof(last_frame_));
        last_rx_ms_ = now_ms;
        has_frame_ = true;
        ++valid_cmd_frames_;
        ++valid_frames_;
      } else if (msg_type == DS5_MSG_APP_CMD_UP) {
        ds5_app_cmd_frame_t app_cmd{};
        std::memcpy(&app_cmd, buf_.data(), sizeof(app_cmd));
        PushAppCmd(app_cmd);
        ++valid_app_cmds_;
        ++valid_frames_;
      }

      ShiftLeft(expected);
      if (len_ > 0U && buf_[0] != DS5_REMOTE_SOF0) {
        ResyncFromOffset(0);
      } else if (len_ >= 2U && buf_[1] != DS5_REMOTE_SOF1) {
        ResyncFromOffset(1);
      }
    }
  }

  std::uint32_t timeout_ms_;
  float deadzone_;
  std::array<std::uint8_t, DS5_MAX_FRAME_SIZE> buf_{};
  std::size_t len_ = 0;
  ds5_cmd_frame_t last_frame_{};
  std::uint32_t last_rx_ms_ = 0;
  bool has_frame_ = false;
  ds5_app_cmd_frame_t stop_cmd_{};
  bool stop_pending_ = false;
  ds5_app_cmd_frame_t preflight_cmd_{};
  bool preflight_pending_ = false;
  std::array<ds5_app_cmd_frame_t, kAppCmdQueueCapacity> cmd_queue_{};
  std::size_t cmd_q_head_ = 0;
  std::size_t cmd_q_count_ = 0;
  std::uint32_t valid_frames_ = 0;
  std::uint32_t valid_cmd_frames_ = 0;
  std::uint32_t valid_app_cmds_ = 0;
  std::uint32_t dropped_app_cmds_ = 0;
  std::uint32_t crc_errors_ = 0;
};

}  // namespace ds5_remote
