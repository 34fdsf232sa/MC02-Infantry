#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "drivers/bmi088_codec.hpp"
#include "drivers/dji_motor.hpp"

namespace {

constexpr float kPi = 3.14159265358979323846f;

}  // namespace

TEST(DjiMotor, EncodesAndClampsCurrentsBigEndian) {
  const auto payload = drivers::EncodeDjiCurrentFrame({0, 16384, -16384, 20000});
  EXPECT_EQ(payload[0], 0x00);
  EXPECT_EQ(payload[1], 0x00);
  EXPECT_EQ(payload[2], 0x40);
  EXPECT_EQ(payload[3], 0x00);
  EXPECT_EQ(payload[4], 0xC0);
  EXPECT_EQ(payload[5], 0x00);
  // 20000 被饱和限幅到 +16384 (0x4000)
  EXPECT_EQ(payload[6], 0x40);
  EXPECT_EQ(payload[7], 0x00);
}

TEST(DjiMotor, DecodesFeedbackAndRejectsInvalidIds) {
  const drivers::CanPayload raw{0x1F, 0xFF, 0xFE, 0x0C, 0x03, 0xE8, 37, 0};
  drivers::DjiFeedback fb{};
  EXPECT_FALSE(drivers::DecodeDjiFeedback(0x200, false, raw, fb));
  EXPECT_FALSE(drivers::DecodeDjiFeedback(0x209, false, raw, fb));
  EXPECT_FALSE(drivers::DecodeDjiFeedback(0x202, true, raw, fb));

  ASSERT_TRUE(drivers::DecodeDjiFeedback(0x204, false, raw, fb));
  EXPECT_EQ(fb.esc_id, 4);
  EXPECT_EQ(fb.ecd, 8191);
  EXPECT_EQ(fb.rpm, -500);
  EXPECT_EQ(fb.raw_current, 1000);
  EXPECT_EQ(fb.temperature_c, 37);
}

TEST(DjiMotor, WheelConversionsMatchRlModelParameters) {
  // 9280 rpm / 15.8 ≈ 61.506 rad/s（对应 MC02-Infantry-RL 空载上限 ~61.35 rad/s）
  const float omega = drivers::WheelRadPerSecFromRpm(9280, 15.8f);
  EXPECT_NEAR(omega, (9280.0f * 2.0f * kPi / 60.0f) / 15.8f, 1e-4f);
  EXPECT_EQ(drivers::WheelRadPerSecFromRpm(1000, 0.0f), 0.0f);

  EXPECT_EQ(drivers::WheelTorqueToC620Current(drivers::kM3508WheelMaxTorqueNm), 16384);
  EXPECT_EQ(drivers::WheelTorqueToC620Current(-drivers::kM3508WheelMaxTorqueNm), -16384);
  EXPECT_EQ(drivers::WheelTorqueToC620Current(0.0f), 0);
  EXPECT_EQ(drivers::WheelTorqueToC620Current(std::numeric_limits<float>::quiet_NaN()), 0);
}

TEST(Bmi088Codec, AccBurstSkipsSpiDummyByteWhileGyroDoesNot) {
  // ACC: rx[0]=addr回显(忽略), rx[1]=dummy(0xAA, 必须跳过!), rx[2..7]=(-100, +1365, -2048) 小端
  const std::array<std::uint8_t, 8> acc_rx{
      0xFF, 0xAA,
      0x9C, 0xFF,  // -100
      0x55, 0x05,  // +1365
      0x00, 0xF8,  // -2048
  };
  const auto acc_raw = drivers::DecodeBmi088AccSpiBurst(acc_rx);
  EXPECT_EQ(acc_raw.x, -100);
  EXPECT_EQ(acc_raw.y, 1365);
  EXPECT_EQ(acc_raw.z, -2048);

  // GYRO: rx[0]=addr回显, rx[1..6]=(+300, -400, +500) 小端，无 dummy byte
  const std::array<std::uint8_t, 7> gyro_rx{
      0xFF,
      0x2C, 0x01,  // +300
      0x70, 0xFE,  // -400
      0xF4, 0x01,  // +500
  };
  const auto gyro_raw = drivers::DecodeBmi088GyroSpiBurst(gyro_rx);
  EXPECT_EQ(gyro_raw.x, 300);
  EXPECT_EQ(gyro_raw.y, -400);
  EXPECT_EQ(gyro_raw.z, 500);
}

TEST(Bmi088Codec, PhysicalScalingAndAxisPermutation) {
  // ±24g 量程下 1g 对应 32768 / 24 ≈ 1365.33 LSB
  const auto acc = drivers::ScaleBmi088Acc({0, 0, 1365}, drivers::Bmi088AccRange::k24G);
  EXPECT_NEAR(acc[2], 9.8043f, 0.01f);

  const auto gyro = drivers::ScaleBmi088Gyro(
      {105, -200, 50}, {5.0f, -200.0f, 50.0f}, drivers::Bmi088GyroRange::k2000Dps);
  const float expected_gx = 100.0f * (2000.0f * (kPi / 180.0f) / 32768.0f);
  EXPECT_NEAR(gyro[0], expected_gx, 1e-6f);
  EXPECT_NEAR(gyro[1], 0.0f, 1e-6f);
  EXPECT_NEAR(gyro[2], 0.0f, 1e-6f);

  // 旋转 90° 的正交轴映射校验
  const drivers::ImuAxisMap map{{1, 0, 2}, {1.0f, -1.0f, 1.0f}};
  ASSERT_TRUE(map.Valid());
  const auto body = map.Map({1.0f, 2.0f, 3.0f});
  EXPECT_FLOAT_EQ(body[0], 2.0f);
  EXPECT_FLOAT_EQ(body[1], -1.0f);
  EXPECT_FLOAT_EQ(body[2], 3.0f);

  // 非置换（重复轴）判定为无效
  const drivers::ImuAxisMap invalid{{0, 0, 2}, {1.0f, 1.0f, 1.0f}};
  EXPECT_FALSE(invalid.Valid());
}
