#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

#include "drivers/bmi088_codec.hpp"
#include "ds5_remote/mc02_receiver.hpp"
#include "ds5_remote/protocol.h"

namespace {

std::array<std::uint8_t, sizeof(ds5_cmd_frame_t)> MakeDs5Cmd(std::uint8_t seq, std::int16_t lx,
                                                             std::int16_t ly, std::int16_t rx,
                                                             std::uint8_t flags) {
  ds5_cmd_frame_t f{};
  f.sof0 = DS5_REMOTE_SOF0;
  f.sof1 = DS5_REMOTE_SOF1;
  f.msg_type = DS5_MSG_CMD_UP;
  f.seq = seq;
  f.lx = lx;
  f.ly = ly;
  f.rx = rx;
  f.ry = 0;
  f.l2 = 200;
  f.r2 = 700;
  f.buttons = DS5_BTN_L1 | DS5_BTN_CROSS;
  f.flags = flags;
  f.battery = 190;
  std::array<std::uint8_t, sizeof(ds5_cmd_frame_t)> raw{};
  std::memcpy(raw.data(), &f, sizeof(f));
  const std::uint16_t crc = ds5_crc16_ccitt(raw.data(), sizeof(f) - sizeof(std::uint16_t));
  std::memcpy(raw.data() + sizeof(f) - sizeof(std::uint16_t), &crc, sizeof(crc));
  return raw;
}

TEST(Ds5TelemetryProtocolTest, FrameSizesFitMc02UartDmaBuffer) {
  // MC02 LibXR UART7 / USART10 的 DMA 发送/接收缓冲区固定为 128 字节 (.axi_ram)。
  EXPECT_EQ(sizeof(ds5_cmd_frame_t), 22U);
  EXPECT_EQ(sizeof(ds5_app_cmd_frame_t), 28U);
  EXPECT_EQ(sizeof(ds5_app_hello_frame_t), 8U);
  EXPECT_EQ(sizeof(ds5_feedback_frame_t), 12U);
  EXPECT_EQ(sizeof(ds5_telemetry_frame_t), 84U);
  EXPECT_EQ(sizeof(ds5_ack_frame_t), 24U);
  EXPECT_EQ(sizeof(ds5_bridge_status_frame_t), 36U);
  EXPECT_LE(sizeof(ds5_feedback_frame_t) + sizeof(ds5_telemetry_frame_t), 128U);
  EXPECT_LE(sizeof(ds5_telemetry_frame_t) + sizeof(ds5_ack_frame_t), 128U);
}

TEST(Ds5TelemetryProtocolTest, ImuAxisCodeRoundTripAll48States) {
  static constexpr std::uint8_t kPerms[6][3] = {
      {0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0},
  };
  std::array<bool, 48> seen{};
  for (int p = 0; p < 6; ++p) {
    for (int sm = 0; sm < 8; ++sm) {
      const std::int8_t sign[3] = {
          (sm & 1) ? static_cast<std::int8_t>(-1) : static_cast<std::int8_t>(1),
          (sm & 2) ? static_cast<std::int8_t>(-1) : static_cast<std::int8_t>(1),
          (sm & 4) ? static_cast<std::int8_t>(-1) : static_cast<std::int8_t>(1),
      };
      std::uint8_t code = 0xFF;
      ASSERT_TRUE(ds5_pack_imu_axis_code(kPerms[p], sign, &code));
      ASSERT_LT(code, 48U);
      EXPECT_FALSE(seen[code]);
      seen[code] = true;

      std::uint8_t ax_out[3]{};
      std::int8_t sg_out[3]{};
      ASSERT_TRUE(ds5_unpack_imu_axis_code(code, ax_out, sg_out));
      for (int i = 0; i < 3; ++i) {
        EXPECT_EQ(ax_out[i], kPerms[p][i]);
        EXPECT_EQ(sg_out[i], sign[i]);
      }

      drivers::ImuAxisMap map{};
      for (std::size_t i = 0; i < 3; ++i) {
        map.axis[i] = ax_out[i];
        map.sign[i] = static_cast<float>(sg_out[i]);
      }
      EXPECT_TRUE(map.Valid());
    }
  }
  const std::uint8_t bad_axis[3] = {0, 0, 2};
  const std::int8_t ok_sign[3] = {1, 1, 1};
  std::uint8_t out_code = 0;
  EXPECT_FALSE(ds5_pack_imu_axis_code(bad_axis, ok_sign, &out_code));
  std::uint8_t ax_out[3]{};
  std::int8_t sg_out[3]{};
  EXPECT_FALSE(ds5_unpack_imu_axis_code(48, ax_out, sg_out));
}

TEST(Ds5TelemetryProtocolTest, InterleavedCmdAndAppCommandStreamWithTimeout) {
  ds5_remote::Receiver rx(80, 0.05f);

  const auto c1 = MakeDs5Cmd(1, 0, 256, -128, DS5_FLAG_BT_CONNECTED | DS5_FLAG_DEADMAN_EN);
  const auto app1 = ds5_remote::Receiver::EncodeAppCommand(
      7, DS5_ACT_SET_WHEEL_MAP, 0, {2, 4, 1, -1}, {0.35f, 1.5f, 0.04f});
  const auto app2 = ds5_remote::Receiver::EncodeAppCommand(
      8, DS5_ACT_SET_TORQUE_SCALE, 1, {0, 0, 0, 0}, {0.42f, 0.0f, 0.0f});

  rx.FeedBytes(c1.data(), c1.size(), 100);
  rx.FeedBytes(app1.data(), app1.size(), 105);
  rx.FeedBytes(app2.data(), app2.size(), 106);

  const auto snap = rx.Snapshot(120);
  EXPECT_TRUE(snap.online);
  EXPECT_TRUE(snap.bt_connected);
  EXPECT_TRUE(snap.enabled);
  EXPECT_GT(snap.ly, 0.45f);
  EXPECT_LT(snap.rx, -0.20f);
  EXPECT_EQ(rx.PendingAppCommands(), 2U);

  ds5_app_cmd_frame_t popped{};
  ASSERT_TRUE(rx.PopAppCommand(popped));
  EXPECT_EQ(popped.seq, 7U);
  EXPECT_EQ(popped.cmd_id, DS5_ACT_SET_WHEEL_MAP);
  EXPECT_EQ(popped.arg_i16[0], 2);
  EXPECT_EQ(popped.arg_i16[1], 4);
  EXPECT_EQ(popped.arg_i16[2], 1);
  EXPECT_EQ(popped.arg_i16[3], -1);
  EXPECT_NEAR(popped.arg_f32[0], 0.35f, 1e-6f);

  ASSERT_TRUE(rx.PopAppCommand(popped));
  EXPECT_EQ(popped.seq, 8U);
  EXPECT_EQ(popped.cmd_id, DS5_ACT_SET_TORQUE_SCALE);
  EXPECT_NEAR(popped.arg_f32[0], 0.42f, 1e-6f);
  EXPECT_FALSE(rx.PopAppCommand(popped));

  // 超时看门狗：超过 80 ms 未收到新的 0x01 控制帧必须归零失能
  const auto expired = rx.Snapshot(200);
  EXPECT_FALSE(expired.online);
  EXPECT_FALSE(expired.enabled);
  EXPECT_FLOAT_EQ(expired.ly, 0.0f);
}

TEST(Ds5TelemetryProtocolTest, SlidingResyncRecoversRealFrameInsideFakePrefix) {
  ds5_remote::Receiver rx(80, 0.05f);

  // 伪造一个看似合法的 0xA5 0x5A 0x02 (28B) 帧头，紧接着在第 4 字节插入真正的 0x01 控制帧与 0x02 急停帧
  std::vector<std::uint8_t> stream = {0xFF, 0xA5, 0x5A, 0x02, 0x99};
  const auto real_cmd = MakeDs5Cmd(12, 0, 512, 0, DS5_FLAG_BT_CONNECTED | DS5_FLAG_DEADMAN_EN);
  const auto real_estop = ds5_remote::Receiver::EncodeAppCommand(99, DS5_ACT_EMERGENCY_STOP);
  stream.insert(stream.end(), real_cmd.begin(), real_cmd.end());
  stream.insert(stream.end(), real_estop.begin(), real_estop.end());

  rx.FeedBytes(stream.data(), stream.size(), 500);

  EXPECT_GE(rx.CrcErrors(), 1U);
  const auto snap = rx.Snapshot(510);
  EXPECT_TRUE(snap.online);
  EXPECT_TRUE(snap.enabled);
  EXPECT_NEAR(snap.ly, 1.0f, 1e-5f);

  ds5_app_cmd_frame_t estop{};
  ASSERT_TRUE(rx.PopAppCommand(estop));
  EXPECT_EQ(estop.seq, 99U);
  EXPECT_EQ(estop.cmd_id, DS5_ACT_EMERGENCY_STOP);
}

TEST(Ds5TelemetryProtocolTest, TelemetryAndAckSerializationChecksumsMatch) {
  ds5_telemetry_frame_t tlm{};
  tlm.uptime_ms = 123456U;
  tlm.rl_mode = 2U;
  tlm.rl_fault = 0U;
  tlm.status_flags = DS5_TLM_STATUS_ARMED | DS5_TLM_STATUS_IMU_ONLINE;
  tlm.q_body[0] = 32767;
  tlm.loop_hz = 500U;
  tlm.infer_last_us = 185U;
  tlm.torque_scale_pct = 50U;

  const auto bytes = ds5_remote::Receiver::FinalizeTelemetry(tlm, 42U);
  EXPECT_EQ(bytes[0], DS5_REMOTE_SOF0);
  EXPECT_EQ(bytes[1], DS5_REMOTE_SOF1);
  EXPECT_EQ(bytes[2], DS5_MSG_TELEMETRY_DOWN);
  EXPECT_EQ(bytes[3], 42U);
  const std::uint16_t calc = ds5_crc16_ccitt(bytes.data(), bytes.size() - 2U);
  EXPECT_EQ(calc, tlm.crc16);

  const auto ack_bytes =
      ds5_remote::Receiver::EncodeAck(77U, DS5_ACT_RUN_BENCHMARK, DS5_ACK_OK, {160, 175, 210, 0}, 100U);
  ds5_ack_frame_t decoded_ack{};
  std::memcpy(&decoded_ack, ack_bytes.data(), sizeof(decoded_ack));
  EXPECT_EQ(decoded_ack.crc16, ds5_crc16_ccitt(ack_bytes.data(), ack_bytes.size() - 2U));
  EXPECT_EQ(decoded_ack.result_i16[1], 175);
}

TEST(Ds5TelemetryProtocolTest, CliOutputSerialization) {
  const std::uint8_t output[] = {'O', 'K', '\n'};
  const auto down = ds5_remote::Receiver::EncodeCliRx(9U, output, sizeof(output));
  ds5_cli_rx_frame_t decoded{};
  std::memcpy(&decoded, down.data(), sizeof(decoded));
  EXPECT_EQ(decoded.msg_type, DS5_MSG_CLI_RX_DOWN);
  EXPECT_EQ(decoded.len, sizeof(output));
  EXPECT_EQ(std::memcmp(decoded.data, output, sizeof(output)), 0);
  EXPECT_EQ(decoded.crc16, ds5_crc16_ccitt(down.data(), down.size() - sizeof(std::uint16_t)));
}

TEST(Ds5TelemetryProtocolTest, CmdFrameCountIgnoresAppCmdsAndSnapshotUsesSafeElapsedMs) {
  ds5_remote::Receiver rx(80, 0.05f);

  const auto c1 = MakeDs5Cmd(1, 0, 0, 0, DS5_FLAG_BT_CONNECTED);
  rx.FeedBytes(c1.data(), c1.size(), 100U);
  const auto s1 = rx.Snapshot(100U);
  EXPECT_TRUE(s1.online);
  EXPECT_TRUE(s1.bt_connected);
  EXPECT_FALSE(s1.enabled);
  EXPECT_EQ(s1.cmd_frame_count, 1U);

  // 0x02 App 命令不得推进 0x01 手柄控制帧序号
  const auto app1 = ds5_remote::Receiver::EncodeAppCommand(2U, DS5_ACT_PING_SENSORS);
  rx.FeedBytes(app1.data(), app1.size(), 105U);
  EXPECT_EQ(rx.Snapshot(110U).cmd_frame_count, 1U);

  // 允许 5 ms ISR 轻微前倾抖动，但拒绝 >= 2^31 ms 伪新鲜回卷
  EXPECT_TRUE(rx.Snapshot(96U).online);
  EXPECT_FALSE(rx.Snapshot(0x80000100U).online);
}

}  // namespace
