#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <vector>

#include "control/full_actor_v4.hpp"
#include "control/rl_chassis_controller.hpp"

namespace {

struct MockPolicy {
  std::array<float, control::kRlActionDim> next_action{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  bool succeed = true;
  int call_count = 0;
  std::vector<float> last_obs{};

  static bool Infer(void* ctx, const float* obs, std::size_t obs_dim,
                    std::array<float, control::kRlActionDim>& action_out) {
    auto* self = static_cast<MockPolicy*>(ctx);
    ++self->call_count;
    self->last_obs.assign(obs, obs + obs_dim);
    if (!self->succeed) {
      return false;
    }
    action_out = self->next_action;
    return true;
  }
};

control::RlChassisState MakeNominalState(const control::RlChassisParams& p) {
  control::RlChassisState s{};
  s.gyro_body = {0.0f, 0.0f, 0.0f};
  s.up_in_body = {0.0f, 0.0f, 1.0f};
  s.q_hip = p.nom_hips;
  s.dq_hip = {0.0f, 0.0f, 0.0f, 0.0f};
  s.dq_wheel = {0.0f, 0.0f};
  s.imu_online = true;
  s.hips_online = true;
  s.wheels_online = true;
  return s;
}

}  // namespace

TEST(RlChassisController, BuildsExactChassis25DAndFullVehicle29DObservations) {
  // 1) ChassisOnly 25D 单帧校验
  control::RlChassisController ctrl_c(
      control::PresetRlChassisParams(control::RlModelKind::kChassisOnly));
  auto st_c = MakeNominalState(ctrl_c.Params());
  st_c.gyro_body = {1.0f, -2.0f, 4.0f};
  st_c.up_in_body = {-0.1f, 0.2f, 0.97f};
  st_c.q_hip = {0.525f, -0.325f, 0.425f, -0.125f};
  st_c.dq_hip = {10.0f, -5.0f, 0.0f, 2.5f};
  st_c.dq_wheel = {20.0f, -40.0f};

  control::RlChassisCommand cmd{1.2f, -1.6f, 0.03f, true};
  const std::array<float, 6> last_act{0.1f, -0.2f, 0.3f, -0.4f, 0.5f, -0.6f};
  std::array<float, control::kRlFullFrameDim> f{};
  ASSERT_EQ(ctrl_c.BuildSingleFrame(st_c, cmd, last_act, f), 25u);

  EXPECT_FLOAT_EQ(f[0], 0.25f);
  EXPECT_FLOAT_EQ(f[1], -0.50f);
  EXPECT_FLOAT_EQ(f[2], 1.00f);
  EXPECT_FLOAT_EQ(f[3], -0.1f);
  EXPECT_FLOAT_EQ(f[4], 0.2f);
  EXPECT_FLOAT_EQ(f[5], 0.97f);
  EXPECT_FLOAT_EQ(f[6], 1.2f);
  EXPECT_FLOAT_EQ(f[7], -0.8f);  // wz * 0.5
  EXPECT_FLOAT_EQ(f[8], 0.3f);   // dz * 10.0
  EXPECT_NEAR(f[9], 0.10f, 1e-6f);
  EXPECT_NEAR(f[10], -0.10f, 1e-6f);
  EXPECT_NEAR(f[11], 0.00f, 1e-6f);
  EXPECT_NEAR(f[12], 0.10f, 1e-6f);
  EXPECT_FLOAT_EQ(f[13], 1.2f);   // 10 * 0.12
  EXPECT_FLOAT_EQ(f[14], -0.6f);  // -5 * 0.12
  EXPECT_FLOAT_EQ(f[17], 1.0f);   // 20 * 0.05
  EXPECT_FLOAT_EQ(f[18], -2.0f);  // -40 * 0.05
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_FLOAT_EQ(f[19u + i], last_act[i]);
  }

  // 2) FullVehicle 29D 单帧校验（未装云台时默认 sin=0, cos=1, pitch=0, dyaw=0）
  control::RlChassisController ctrl_f(
      control::PresetRlChassisParams(control::RlModelKind::kFullVehicle));
  auto st_f = MakeNominalState(ctrl_f.Params());
  ASSERT_EQ(ctrl_f.BuildSingleFrame(st_f, cmd, last_act, f), 29u);
  EXPECT_FLOAT_EQ(f[19], 0.0f);
  EXPECT_FLOAT_EQ(f[20], 1.0f);
  EXPECT_FLOAT_EQ(f[21], 0.0f);
  EXPECT_FLOAT_EQ(f[22], 0.0f);
  EXPECT_FLOAT_EQ(f[23], 0.1f);
  EXPECT_FLOAT_EQ(f[28], -0.6f);
}

TEST(RlChassisController, HistoryInitializationFifoOrderAnd50HzDecimation) {
  auto params = control::PresetRlChassisParams(control::RlModelKind::kChassisOnly);
  params.soft_start_steps = 0;  // 关闭软启动以便直接观测策略节拍
  params.policy_decimation = 10;
  control::RlChassisController ctrl(params);

  MockPolicy policy{};
  policy.next_action = {0.2f, -0.2f, 0.2f, -0.2f, 0.5f, 0.5f};

  auto st = MakeNominalState(params);
  control::RlChassisCommand cmd{0.5f, 0.0f, 0.0f, true};

  // 第 0 拍：触发首次推理，5 帧历史全部填充为首帧，且首帧内 last_action 全 0
  auto out0 = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  ASSERT_TRUE(out0.policy_updated);
  ASSERT_EQ(policy.call_count, 1);
  ASSERT_EQ(policy.last_obs.size(), 125u);
  for (std::size_t h = 0; h < 5; ++h) {
    EXPECT_FLOAT_EQ(policy.last_obs[h * 25u + 6u], 0.5f);
    EXPECT_FLOAT_EQ(policy.last_obs[h * 25u + 19u], 0.0f);
  }

  // 第 1..9 拍（中间 9 个 2ms 子步）：不触发推理，复用上一动作
  for (int tick = 1; tick < 10; ++tick) {
    auto out_mid = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
    EXPECT_FALSE(out_mid.policy_updated);
  }
  EXPECT_EQ(policy.call_count, 1);

  // 第 10 拍（t = 20ms）：改变 vx=1.1，触发第 2 次推理，最新帧位于末尾 [100..124]
  cmd.vx = 1.1f;
  auto out10 = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  ASSERT_TRUE(out10.policy_updated);
  ASSERT_EQ(policy.call_count, 2);
  // 前 4 帧 [0..3] 仍为旧 vx=0.5，第 5 帧 [4] 为新 vx=1.1 且带入上一动作 0.2
  for (std::size_t h = 0; h < 4; ++h) {
    EXPECT_FLOAT_EQ(policy.last_obs[h * 25u + 6u], 0.5f);
  }
  EXPECT_FLOAT_EQ(policy.last_obs[4u * 25u + 6u], 1.1f);
  EXPECT_FLOAT_EQ(policy.last_obs[4u * 25u + 19u], 0.2f);
}

TEST(RlChassisController, AsymmetricPairDifferentialClampAndTorqueSpeedEnvelope) {
  auto params = control::PresetRlChassisParams(control::RlModelKind::kChassisOnly);
  params.soft_start_steps = 0;
  control::RlChassisController ctrl(params);

  // 令前髋打满 +1 (0.425 + 0.45 = +0.80 限幅)，后髋打满 -1 (-0.225 - 0.45 = -0.675)
  // 原始差值 0.80 - (-0.675) = 1.475 > pair_diff_max(1.10)，应被围绕中点对称夹紧到 1.10
  MockPolicy policy{};
  policy.next_action = {1.0f, -1.0f, 1.0f, -1.0f, 1.0f, -1.0f};

  auto st = MakeNominalState(params);
  // 让左轮顺向高速接近空载上限 61.35 rad/s，验证速度-力矩外特性自动降额至 0
  st.dq_wheel = {61.35f, 0.0f};
  control::RlChassisCommand cmd{0.0f, 0.0f, 0.0f, true};

  const auto out = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  EXPECT_NEAR(out.q_hip_target[0] - out.q_hip_target[1], 1.10f, 1e-5f);
  EXPECT_NEAR(out.tau_wheel[0], 0.0f, 1e-4f);
  EXPECT_NEAR(out.tau_wheel[1], -4.1633f, 1e-4f);
}

TEST(RlChassisController, SafetyFaultLatchesZeroTorqueUntilDeadmanReleased) {
  auto params = control::PresetRlChassisParams(control::RlModelKind::kChassisOnly);
  params.soft_start_steps = 10;
  control::RlChassisController ctrl(params);
  MockPolicy policy{};
  policy.next_action = {0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 0.5f};

  auto st = MakeNominalState(params);
  control::RlChassisCommand cmd{0.0f, 0.0f, 0.0f, true};

  // 正常启动第 1 拍：进入 SoftStart，alpha = 0.1
  auto out1 = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  EXPECT_EQ(out1.mode, control::RlMode::kSoftStart);
  EXPECT_NEAR(out1.soft_start_alpha, 0.1f, 1e-5f);
  EXPECT_GT(std::fabs(out1.tau_wheel[0]), 0.0f);

  // 模拟车身倾倒超过 60° (up_z = 0.3 < 0.5)：立即锁存 TILT_EXCEEDED 并输出严格零力矩
  st.up_in_body = {0.95f, 0.0f, 0.30f};
  auto out_fault = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  EXPECT_EQ(out_fault.mode, control::RlMode::kFault);
  EXPECT_EQ(out_fault.fault, control::RlFault::kTiltExceeded);
  EXPECT_FLOAT_EQ(out_fault.hip_kp, 0.0f);
  EXPECT_FLOAT_EQ(out_fault.hip_kd, 0.0f);
  for (float t : out_fault.tau_hip) EXPECT_FLOAT_EQ(t, 0.0f);
  for (float t : out_fault.tau_wheel) EXPECT_FLOAT_EQ(t, 0.0f);

  // 即使被扶正 (up_z = 1.0)，只要没松开使能键，依然锁存在 FAULT，防止意外暴冲
  st.up_in_body = {0.0f, 0.0f, 1.0f};
  auto out_latched = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  EXPECT_EQ(out_latched.mode, control::RlMode::kFault);
  EXPECT_FLOAT_EQ(out_latched.tau_wheel[0], 0.0f);

  // 松开使能键后故障解除，回到 DISABLED；再次按住使能键即可正常重新启动
  cmd.enabled = false;
  auto out_dis = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  EXPECT_EQ(out_dis.mode, control::RlMode::kDisabled);
  EXPECT_EQ(out_dis.fault, control::RlFault::kNone);

  cmd.enabled = true;
  auto out_restart = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  EXPECT_EQ(out_restart.mode, control::RlMode::kSoftStart);
}

TEST(RlChassisController, V4SpringlessPresetHeightScaledFeedforwardAndInference) {
  auto params = control::PresetRlChassisParams(control::RlModelKind::kFullVehicle);
  EXPECT_TRUE(params.height_scaled_hip_ff);
  EXPECT_FLOAT_EQ(params.hip_kp, 80.0f);
  EXPECT_FLOAT_EQ(params.hip_kd, 2.6f);
  EXPECT_FLOAT_EQ(params.hip_span, 0.35f);
  EXPECT_FLOAT_EQ(params.hip_ff[0], 2.4989f);
  EXPECT_FLOAT_EQ(params.hip_ff[1], -10.2442f);

  params.soft_start_steps = 0;
  params.torque_scale = 1.0f;
  control::RlChassisController ctrl(params);
  auto st = MakeNominalState(params);
  MockPolicy mock{};

  // dz = +0.06 m -> ff_scale = 1 - 2.4 * 0.06 = 0.856
  auto out_hi = ctrl.Step(st, {0.0f, 0.0f, 0.06f, true}, &MockPolicy::Infer, &mock);
  EXPECT_NEAR(out_hi.tau_hip_ff[0], 2.4989f * 0.856f, 1e-4f);
  EXPECT_NEAR(out_hi.tau_hip_ff[1], -10.2442f * 0.856f, 1e-4f);

  // 直接验证车端 W8A16 full_actor_v4 与 ONNX Runtime 黄金参考向量一致
  auto make_obs = [](float vx, float wz, float dz, float pitch_s) {
    std::array<float, 29> f{};
    f[3] = pitch_s;
    f[5] = std::sqrt(std::max(0.0f, 1.0f - pitch_s * pitch_s));
    f[6] = vx;
    f[7] = wz * 0.5f;
    f[8] = dz * 10.0f;
    f[20] = 1.0f;
    std::array<float, control::kFullActorV4ObsDim> obs{};
    for (std::size_t k = 0; k < 5; ++k) {
      for (std::size_t j = 0; j < 29; ++j) {
        obs[k * 29u + j] = f[j];
      }
    }
    return obs;
  };

  std::array<float, control::kRlActionDim> act{};
  const auto obs_stand = make_obs(0.0f, 0.0f, 0.0f, 0.0f);
  ASSERT_TRUE(control::InferFullActorV4(obs_stand.data(), obs_stand.size(), act));
  const std::array<float, 6> ort_stand{0.18391f, -0.02094f, 0.17080f, -0.00442f, 0.01101f, 0.01421f};
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(act[i], ort_stand[i], 0.015f);
  }

  const auto obs_walk = make_obs(0.8f, 0.0f, 0.0f, 0.02f);
  ASSERT_TRUE(control::InferFullActorV4(obs_walk.data(), obs_walk.size(), act));
  const std::array<float, 6> ort_walk{0.27803f, 0.48343f, 0.27904f, 0.48436f, -0.26350f, -0.27899f};
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(act[i], ort_walk[i], 0.015f);
  }

  const auto obs_climb = make_obs(0.55f, 0.15f, 0.03f, 0.12f);
  ASSERT_TRUE(control::InferFullActorV4(obs_climb.data(), obs_climb.size(), act));
  const std::array<float, 6> ort_climb{0.12241f, 0.27987f, 0.20129f, 0.32543f, -0.70668f, -0.63651f};
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(act[i], ort_climb[i], 0.015f);
  }
}
