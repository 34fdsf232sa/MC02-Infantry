#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "control/mahony_ahrs.hpp"

namespace {

constexpr float kG = 9.80665f;

}  // namespace

TEST(MahonyAhrs, UprightUpInBodyMatchesRlConvention) {
  control::MahonyAhrs ahrs;
  const auto up = ahrs.UpInBody();
  EXPECT_NEAR(up[0], 0.0f, 1e-6f);
  EXPECT_NEAR(up[1], 0.0f, 1e-6f);
  EXPECT_NEAR(up[2], 1.0f, 1e-6f);

  // 静止水平输入 [0, 0, +g] 保持 [0, 0, +1]
  for (int i = 0; i < 200; ++i) {
    ahrs.Update({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, kG}, 0.002f);
  }
  const auto up_after = ahrs.UpInBody();
  EXPECT_NEAR(up_after[0], 0.0f, 1e-5f);
  EXPECT_NEAR(up_after[1], 0.0f, 1e-5f);
  EXPECT_NEAR(up_after[2], 1.0f, 1e-5f);
}

TEST(MahonyAhrs, PositivePitchNoseDownAndPositiveRollRightDownSigns) {
  // 1) 绕 +Y 正向旋转 +theta（车头低头）：世界 +Z 在机体系投影为 [-sin(theta), 0, cos(theta)]
  const float pitch_rad = 0.30f;
  const control::Vec3 acc_pitched{
      -kG * std::sin(pitch_rad),
      0.0f,
      kG * std::cos(pitch_rad),
  };

  control::MahonyAhrs ahrs;
  ASSERT_TRUE(ahrs.InitFromAccel(acc_pitched));
  const auto up_p = ahrs.UpInBody();
  EXPECT_NEAR(up_p[0], -std::sin(pitch_rad), 1e-5f);
  EXPECT_NEAR(up_p[1], 0.0f, 1e-5f);
  EXPECT_NEAR(up_p[2], std::cos(pitch_rad), 1e-5f);
  EXPECT_NEAR(ahrs.RollPitchYaw().pitch, pitch_rad, 1e-4f);
  EXPECT_NEAR(ahrs.RollPitchYaw().roll, 0.0f, 1e-5f);

  // 从水平初值靠 Mahony 互补滤波亦收敛到同一姿态
  ahrs.Reset();
  for (int i = 0; i < 4000; ++i) {
    ahrs.Update({0.0f, 0.0f, 0.0f}, acc_pitched, 0.002f);
  }
  EXPECT_NEAR(ahrs.RollPitchYaw().pitch, pitch_rad, 3e-3f);

  // 2) 绕 +X 正向旋转 +phi（左抬右压）：世界 +Z 在机体系投影为 [0, +sin(phi), cos(phi)]
  const float roll_rad = -0.25f;
  const control::Vec3 acc_rolled{
      0.0f,
      kG * std::sin(roll_rad),
      kG * std::cos(roll_rad),
  };
  ASSERT_TRUE(ahrs.InitFromAccel(acc_rolled));
  const auto up_r = ahrs.UpInBody();
  EXPECT_NEAR(up_r[0], 0.0f, 1e-5f);
  EXPECT_NEAR(up_r[1], std::sin(roll_rad), 1e-5f);
  EXPECT_NEAR(up_r[2], std::cos(roll_rad), 1e-5f);
  EXPECT_NEAR(ahrs.RollPitchYaw().roll, roll_rad, 1e-4f);
}

TEST(MahonyAhrs, RejectsHighGImpactAndCompensatesConstantGyroBias) {
  control::MahonyConfig cfg;
  cfg.kp = 2.0f;
  cfg.ki = 0.40f;
  control::MahonyAhrs ahrs(cfg);

  // 存在 0.04 rad/s 常值俯仰陀螺零偏，静止 15 秒（3 个积分时间常数）后积分器抵消零偏
  for (int i = 0; i < 7500; ++i) {
    ahrs.Update({0.0f, 0.04f, 0.0f}, {0.0f, 0.0f, kG}, 0.002f);
  }
  EXPECT_NEAR(ahrs.RollPitchYaw().pitch, 0.0f, 2e-3f);
  EXPECT_NEAR(ahrs.IntegralBias()[1], -0.04f, 3e-3f);

  // 突发 25 m/s² 横向冲击（超出 acc_norm_max=14），不应把姿态拉歪，也不应产生 NaN
  ahrs.Update({0.0f, 0.0f, 0.0f}, {25.0f, 0.0f, kG}, 0.002f);
  EXPECT_NEAR(ahrs.RollPitchYaw().pitch, 0.0f, 2e-3f);

  const float nan = std::numeric_limits<float>::quiet_NaN();
  ahrs.Update({nan, 0.0f, 0.0f}, {0.0f, 0.0f, kG}, 0.002f);
  EXPECT_TRUE(std::isfinite(ahrs.UpInBody()[2]));
}
