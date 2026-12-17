#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include "control/lqr_standup_controller.hpp"

TEST(LqrStandupController, HeadlessDeepCrouchDelay0MatchesPython) {
  control::LqrStandupParams p{};
  p.headless = true;
  p.ramp_s = 1.15;
  p.delay_s = 0.0;
  control::LQRStandupController ctrl(p);

  const std::array<double, 3> up{-std::sin(0.12), 0.0, std::cos(0.12)};
  const std::array<double, 3> gyro{0.02, -0.05, 0.01};
  const std::array<double, 4> q{0.425 - 0.85, -0.225 + 0.85, 0.425 - 0.85, -0.225 + 0.85};
  const std::array<double, 4> dq{0.1, -0.1, 0.1, -0.1};
  const std::array<double, 2> dw{0.5, -0.5};

  const auto r0 = ctrl.Step(up, gyro, q, dq, dw, 0.005);
  ASSERT_TRUE(r0.valid);
  EXPECT_FALSE(r0.ready_for_rl_walk);
  const std::array<double, 6> exp0{
      1.3003566889136127, -1.4265128921753376, 1.3035966889136128,
      -1.4297528921753377, -0.13645833300265642, -0.1396583330026564};
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(r0.tau_chassis[i], exp0[i], 1e-6);
  }
  EXPECT_NEAR(r0.L0_est, 0.08145655844167894, 1e-6);
  EXPECT_NEAR(r0.v_est, -0.006734897816776785, 1e-6);

  control::LqrStandupOutput r4{};
  for (int k = 1; k <= 4; ++k) {
    r4 = ctrl.Step(up, gyro, q, dq, dw, 0.005);
    ASSERT_TRUE(r4.valid);
  }
  const std::array<double, 6> exp4{
      2.171268498216581, -2.3717631822615926, 2.177216455351941,
      -2.3777111393969523, -0.41224278806387105, -0.415442788063871};
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(r4.tau_chassis[i], exp4[i], 1e-6);
  }
  EXPECT_NEAR(r4.L0_est, 0.08165782489177445, 1e-6);
}

TEST(LqrStandupController, HeadlessDelay20MsAndDwellReadyMatchesPython) {
  control::LqrStandupParams p{};
  p.headless = true;
  p.ramp_s = 1.15;
  p.delay_s = 0.02;
  control::LQRStandupController ctrl(p);

  const std::array<double, 3> up{0.0, 0.0, 1.0};
  const std::array<double, 3> gyro{0.0, 0.0, 0.0};
  const std::array<double, 4> q{0.425, -0.225, 0.425, -0.225};
  const std::array<double, 4> dq{0.0, 0.0, 0.0, 0.0};
  const std::array<double, 2> dw{0.0, 0.0};

  int ready_tick = -1;
  control::LqrStandupOutput r5{};
  control::LqrStandupOutput r_ready{};
  control::LqrStandupOutput r300{};

  for (int k = 0; k < 320; ++k) {
    const auto r = ctrl.Step(up, gyro, q, dq, dw, 0.005);
    ASSERT_TRUE(r.valid);
    if (k == 5) r5 = r;
    if (r.ready_for_rl_walk && ready_tick < 0) {
      ready_tick = k;
      r_ready = r;
    }
    if (k == 300) r300 = r;
  }

  const std::array<double, 6> exp_t5{
      8.275543812580306, -9.392112101432597, 8.275543812580306,
      -9.392112101432597, 0.02186248994279841, 0.02186248994279841};
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(r5.tau_chassis[i], exp_t5[i], 1e-6);
  }
  EXPECT_NEAR(r5.L0_est, 0.2765389480010328, 1e-6);

  EXPECT_EQ(ready_tick, 291);
  EXPECT_NEAR(r_ready.elapsed_s, 1.455, 1e-6);
  const std::array<double, 6> exp_300{
      7.004849144728721, -7.989734992865019, 7.004849144728721,
      -7.989734992865019, 0.015566475243825092, 0.015566475243825092};
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(r300.tau_chassis[i], exp_300[i], 1e-6);
  }
}

TEST(LqrStandupController, FullVehicleDelay20MsMatchesPython) {
  control::LqrStandupParams p{};
  p.headless = false;
  p.ramp_s = 1.15;
  p.delay_s = 0.02;
  control::LQRStandupController ctrl(p);

  const std::array<double, 3> up{-0.03, 0.02, std::sqrt(1.0 - 0.03 * 0.03 - 0.02 * 0.02)};
  const std::array<double, 3> gyro{0.05, -0.04, 0.1};
  const std::array<double, 4> q{0.1, 0.05, 0.08, 0.03};
  const std::array<double, 4> dq{0.2, -0.2, 0.15, -0.15};
  const std::array<double, 2> dw{1.0, 0.8};

  control::LqrStandupOutput r0{};
  control::LqrStandupOutput r7{};
  for (int k = 0; k <= 7; ++k) {
    const auto r = ctrl.Step(up, gyro, q, dq, dw, 0.005);
    ASSERT_TRUE(r.valid);
    if (k == 0) r0 = r;
    if (k == 7) r7 = r;
  }

  const std::array<double, 6> exp0{
      10.457513176432972, -11.5427183598395, 11.236870859698367,
      -11.188484774040328, -0.1464129463556447, -0.23350442187112772};
  const std::array<double, 6> exp7{
      8.719787956771285, -9.813637811648364, 9.142638421521568,
      -9.877875456242185, -0.07806341273341152, -0.14230587855787769};
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(r0.tau_chassis[i], exp0[i], 1e-6);
    EXPECT_NEAR(r7.tau_chassis[i], exp7[i], 1e-6);
  }
  EXPECT_NEAR(r7.L0_est, 0.23581882194955875, 1e-6);
  EXPECT_NEAR(r7.v_est, 0.04348107210419995, 1e-6);
}

TEST(LqrStandupController, WalkHistoryActorTorqueAndBlendMatchPython) {
  const std::array<double, 3> up{0.0, 0.0, 1.0};
  const std::array<double, 3> gyro{0.0, 0.0, 0.0};
  const std::array<double, 4> q{0.425, -0.225, 0.425, -0.225};
  const std::array<double, 4> dq{0.0, 0.0, 0.0, 0.0};
  const std::array<double, 2> dw{0.0, 0.0};

  control::WalkHistoryBuffer wh(true);
  wh.RecordApplied({7.0, -7.8, 7.1, -8.0, 0.5, -0.5}, q, dq);
  const std::array<double, 6> exp_last{
      -0.0008306626108270773, 0.021636500596075754, -0.0028441061551261553,
      0.01836467670598287, 0.11904761904761904, -0.11904761904761904};
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(wh.LastAction()[i], exp_last[i], 1e-9);
  }

  for (int k = 0; k < 4; ++k) {
    EXPECT_FALSE(wh.Push(up, gyro, q, dq, dw));
  }
  EXPECT_TRUE(wh.Push(up, gyro, q, dq, dw));
  EXPECT_FLOAT_EQ(wh.Obs()[5], 1.0f);
  EXPECT_FLOAT_EQ(wh.Obs()[20], 1.0f);
  EXPECT_NEAR(wh.Obs()[9], -0.0014485633f, 1e-6f);
  EXPECT_NEAR(wh.Obs()[23], -0.0008306626f, 1e-6f);

  const auto walk_tau =
      control::ComputeLqrActorTorque({0.1, -0.1, 0.1, -0.1, 0.3, -0.2}, q, dq, dw, 0.02, true);
  const std::array<double, 6> exp_walk{
      9.491704625837894, -10.828515937742546, 9.64063721242982,
      -10.927466118690445, 1.26, -0.84};
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(walk_tau[i], exp_walk[i], 1e-6);
  }

  const auto blend_tau =
      control::BlendStandAndWalk({7.0, -7.8, 7.1, -8.0, 0.5, -0.5}, walk_tau, 0.10, dq, dw);
  const std::array<double, 6> exp_blend{
      8.245852312918947, -9.314257968871273, 8.370318606214909,
      -9.463733059345223, 0.88, -0.67};
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(blend_tau[i], exp_blend[i], 1e-6);
  }
}

TEST(LqrStandupController, Alternating4Ms6MsPredictorMaintainsExact40MsWindowAndTorqueOverride) {
  control::LqrStandupParams p_fixed{};
  p_fixed.headless = true;
  p_fixed.ramp_s = 1.15;
  p_fixed.delay_s = 0.020;

  control::LqrStandupParams p_alt = p_fixed;
  p_alt.nominal_dt = 0.005;

  control::LQRStandupController ctrl_fixed(p_fixed);
  control::LQRStandupController ctrl_alt(p_alt);
  control::LQRStandupController ctrl_override(p_alt);

  const std::array<double, 3> up{-0.04, 0.01, std::sqrt(1.0 - 0.04 * 0.04 - 0.01 * 0.01)};
  const std::array<double, 3> gyro{0.02, -0.05, 0.03};
  const std::array<double, 4> q{0.35, -0.15, 0.35, -0.15};
  const std::array<double, 4> dq{0.1, -0.1, 0.1, -0.1};
  const std::array<double, 2> dw{0.4, -0.4};

  control::LqrStandupOutput last_fixed{};
  control::LqrStandupOutput last_alt{};
  control::LqrStandupOutput last_ovr{};
  for (int k = 0; k < 20; ++k) {
    const double dt_alt = (k % 2 == 0) ? 0.004 : 0.006;
    last_fixed = ctrl_fixed.Step(up, gyro, q, dq, dw, 0.005);
    last_alt = ctrl_alt.Step(up, gyro, q, dq, dw, dt_alt);
    last_ovr = ctrl_override.Step(up, gyro, q, dq, dw, dt_alt);
    ASSERT_TRUE(last_fixed.valid);
    ASSERT_TRUE(last_alt.valid);
    ASSERT_TRUE(last_ovr.valid);
    // 将其中一路控制器的队列尾拍覆写为零力矩（模拟 scale=0 限幅）
    ctrl_override.OverrideLastPendingTorque({0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  }

  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(last_alt.tau_chassis[i], last_fixed.tau_chassis[i], 0.08);
  }
  EXPECT_GT(std::fabs(last_ovr.tau_chassis[0] - last_alt.tau_chassis[0]), 0.05);
}
