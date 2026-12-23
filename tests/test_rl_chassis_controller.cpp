#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "control/rl_chassis_controller.hpp"
#include "control/w8a16_actor.hpp"
#include "standup_monitor.hpp"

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

struct W8A16PolicyBinding {
  const control::W8A16ActorWeights* weights = &control::kW8A16StandFlatV6Headless;
  int call_count = 0;

  static bool Infer(void* ctx, const float* obs, std::size_t obs_dim,
                    std::array<float, control::kRlActionDim>& action_out) {
    auto* self = static_cast<W8A16PolicyBinding*>(ctx);
    ++self->call_count;
    return control::InferW8A16Actor(*self->weights, obs, obs_dim, action_out);
  }
};

control::RlChassisState MakeNominalState(const control::RlChassisParams& p) {
  control::RlChassisState s{};
  s.gyro_body = {0.0f, 0.0f, 0.0f};
  s.up_in_body = {0.0f, 0.0f, 1.0f};
  s.q_hip = p.actor_nom_hips;
  s.dq_hip = {0.0f, 0.0f, 0.0f, 0.0f};
  s.dq_wheel = {0.0f, 0.0f};
  s.imu_online = true;
  s.hips_online = true;
  s.wheels_online = true;
  return s;
}

}  // namespace

TEST(RlChassisController, BuildsExactHeadless145DAndFullVehicleAndLegacy25DObservations) {
  // 1) Headless v6 29D 单帧校验：即使传入 gimbal_online=true，通道 [19..22] 仍固定 [0, 1, 0, 0]
  control::RlChassisController ctrl_h(
      control::PresetRlChassisParams(control::StandupMode::kRlUnifiedHeadless));
  auto st_h = MakeNominalState(ctrl_h.Params());
  st_h.gyro_body = {1.0f, -2.0f, 4.0f};
  st_h.up_in_body = {-0.1f, 0.2f, 0.97f};
  st_h.q_hip = {
      ctrl_h.Params().actor_nom_hips[0] + 0.10f,
      ctrl_h.Params().actor_nom_hips[1] - 0.10f,
      ctrl_h.Params().actor_nom_hips[2],
      ctrl_h.Params().actor_nom_hips[3] + 0.10f,
  };
  st_h.dq_hip = {10.0f, -5.0f, 0.0f, 2.5f};
  st_h.dq_wheel = {20.0f, -40.0f};
  st_h.gimbal_online = true;
  st_h.gimbal_yaw = 0.7f;
  st_h.gimbal_pitch = 0.2f;
  st_h.gimbal_yaw_rate = 1.5f;

  control::RlChassisCommand cmd{0.5f, -0.8f, 0.03f, true};
  const std::array<float, 6> last_act{0.1f, -0.2f, 0.3f, -0.4f, 0.5f, -0.6f};
  std::array<float, control::kRlFullFrameDim> f{};
  ASSERT_EQ(ctrl_h.BuildSingleFrame(st_h, cmd, last_act, f), 29u);

  EXPECT_FLOAT_EQ(f[0], 0.25f);
  EXPECT_FLOAT_EQ(f[1], -0.50f);
  EXPECT_FLOAT_EQ(f[2], 1.00f);
  EXPECT_FLOAT_EQ(f[3], -0.1f);
  EXPECT_FLOAT_EQ(f[4], 0.2f);
  EXPECT_FLOAT_EQ(f[5], 0.97f);
  EXPECT_FLOAT_EQ(f[6], 0.5f);
  EXPECT_FLOAT_EQ(f[7], -0.4f);
  EXPECT_FLOAT_EQ(f[8], 0.3f);
  EXPECT_NEAR(f[9], 0.10f, 1e-6f);
  EXPECT_NEAR(f[10], -0.10f, 1e-6f);
  EXPECT_NEAR(f[11], 0.00f, 1e-6f);
  EXPECT_NEAR(f[12], 0.10f, 1e-6f);
  EXPECT_FLOAT_EQ(f[19], 0.0f);
  EXPECT_FLOAT_EQ(f[20], 1.0f);
  EXPECT_FLOAT_EQ(f[21], 0.0f);
  EXPECT_FLOAT_EQ(f[22], 0.0f);
  EXPECT_FLOAT_EQ(f[23], 0.1f);
  EXPECT_FLOAT_EQ(f[28], -0.6f);

  // 2) FullVehicle 29D（gimbal_online=true 写入实测值）
  control::RlChassisController ctrl_f(
      control::PresetRlChassisParams(control::StandupMode::kRlUnifiedFull));
  ASSERT_EQ(ctrl_f.BuildSingleFrame(st_h, cmd, last_act, f), 29u);
  EXPECT_NEAR(f[19], std::sin(0.7f), 1e-6f);
  EXPECT_NEAR(f[20], std::cos(0.7f), 1e-6f);
  EXPECT_NEAR(f[21], 0.4f, 1e-6f);
  EXPECT_NEAR(f[22], 0.3f, 1e-6f);

  // 3) Legacy25D 兼容帧格式
  control::RlChassisController ctrl_l(
      control::PresetRlChassisParams(control::RlModelKind::kLegacy25D));
  ASSERT_EQ(ctrl_l.BuildSingleFrame(st_h, cmd, last_act, f), 25u);
  EXPECT_FLOAT_EQ(f[19], 0.1f);
}

TEST(RlChassisController, HistoryInitializationFifoOrderAnd50HzDecimation) {
  auto params = control::PresetRlChassisParams(control::RlModelKind::kLegacy25D);
  params.soft_start_steps = 0;
  params.policy_decimation = 10;
  control::RlChassisController ctrl(params);

  MockPolicy policy{};
  policy.next_action = {0.2f, -0.2f, 0.2f, -0.2f, 0.5f, 0.5f};

  auto st = MakeNominalState(params);
  control::RlChassisCommand cmd{0.5f, 0.0f, 0.0f, true};

  auto out0 = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  ASSERT_TRUE(out0.policy_updated);
  ASSERT_EQ(policy.call_count, 1);
  ASSERT_EQ(policy.last_obs.size(), 125u);
  for (std::size_t h = 0; h < 5; ++h) {
    EXPECT_FLOAT_EQ(policy.last_obs[h * 25u + 6u], 0.5f);
    EXPECT_FLOAT_EQ(policy.last_obs[h * 25u + 19u], 0.0f);
  }

  for (int tick = 1; tick < 10; ++tick) {
    auto out_mid = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
    EXPECT_FALSE(out_mid.policy_updated);
  }
  EXPECT_EQ(policy.call_count, 1);

  cmd.vx = 1.1f;
  auto out10 = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  ASSERT_TRUE(out10.policy_updated);
  ASSERT_EQ(policy.call_count, 2);
  for (std::size_t h = 0; h < 4; ++h) {
    EXPECT_FLOAT_EQ(policy.last_obs[h * 25u + 6u], 0.5f);
  }
  EXPECT_FLOAT_EQ(policy.last_obs[4u * 25u + 6u], 1.1f);
  EXPECT_FLOAT_EQ(policy.last_obs[4u * 25u + 19u], 0.2f);
}

TEST(RlChassisController, UnifiedHeadlessWarmupAndRestartPreserve145DHistoryAndCadence) {
  const auto params =
      control::PresetRlChassisParams(control::StandupMode::kRlUnifiedHeadless);
  control::RlChassisController ctrl(params);
  auto state = MakeNominalState(params);
  MockPolicy policy{};
  policy.next_action = {0.2f, -0.2f, 0.1f, -0.1f, 0.5f, -0.5f};
  control::RlChassisCommand command{};

  // The app keeps Step disabled throughout motor enable and feedback warmup.
  for (int tick = 0; tick < 16; ++tick) {
    const auto output = ctrl.Step(state, command, &MockPolicy::Infer, &policy);
    EXPECT_EQ(output.mode, control::RlMode::kDisabled);
    EXPECT_FALSE(output.policy_updated);
    for (float torque : output.tau_hip) EXPECT_FLOAT_EQ(torque, 0.0f);
    for (float torque : output.tau_wheel) EXPECT_FLOAT_EQ(torque, 0.0f);
  }
  EXPECT_EQ(policy.call_count, 0);

  command = {0.6f, 0.8f, 0.04f, true};
  for (int tick = 0; tick <= 20; ++tick) {
    state.gyro_body[0] = static_cast<float>(tick) * 0.1f;
    const auto output = ctrl.Step(state, command, &MockPolicy::Infer, &policy);
    ASSERT_EQ(output.mode, control::RlMode::kSoftStart);
    EXPECT_EQ(output.policy_updated, tick % 10 == 0);
    EXPECT_EQ(policy.call_count, tick / 10 + 1);
    ASSERT_EQ(policy.last_obs.size(), 145u);
    if (tick == 10) {
      for (std::size_t history = 0; history < 4; ++history) {
        EXPECT_FLOAT_EQ(policy.last_obs[history * 29u], 0.0f);
      }
      EXPECT_FLOAT_EQ(policy.last_obs[4u * 29u], 0.25f);
      EXPECT_FLOAT_EQ(policy.last_obs[4u * 29u + 23u], 0.2f);
    }
  }
  EXPECT_EQ(ctrl.PolicyStepCount(), 3u);

  command.enabled = false;
  const auto stopped = ctrl.Step(state, command, &MockPolicy::Infer, &policy);
  EXPECT_EQ(stopped.mode, control::RlMode::kDisabled);
  EXPECT_EQ(policy.call_count, 3);
  EXPECT_EQ(ctrl.PolicyStepCount(), 0u);

  command.enabled = true;
  const auto restarted = ctrl.Step(state, command, &MockPolicy::Infer, &policy);
  ASSERT_EQ(restarted.mode, control::RlMode::kSoftStart);
  EXPECT_TRUE(restarted.policy_updated);
  EXPECT_EQ(policy.call_count, 4);
  ASSERT_EQ(policy.last_obs.size(), 145u);
  for (std::size_t history = 0; history < 5; ++history) {
    EXPECT_FLOAT_EQ(policy.last_obs[history * 29u], 0.5f);
    // Startup command hold and previous actions restart with fresh history.
    for (std::size_t channel = 6; channel <= 8; ++channel) {
      EXPECT_FLOAT_EQ(policy.last_obs[history * 29u + channel], 0.0f);
    }
    for (std::size_t action = 0; action < 6; ++action) {
      EXPECT_FLOAT_EQ(policy.last_obs[history * 29u + 23u + action], 0.0f);
    }
  }
}

TEST(RlChassisController, AsymmetricPairDifferentialClampAndTorqueSpeedEnvelope) {
  auto params = control::PresetRlChassisParams(control::RlModelKind::kLegacy25D);
  params.soft_start_steps = 0;
  control::RlChassisController ctrl(params);

  MockPolicy policy{};
  policy.next_action = {1.0f, -1.0f, 1.0f, -1.0f, 1.0f, -1.0f};

  auto st = MakeNominalState(params);
  st.dq_wheel = {61.35f, 0.0f};
  control::RlChassisCommand cmd{0.0f, 0.0f, 0.0f, true};

  const auto out = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  EXPECT_NEAR(out.q_hip_target[0] - out.q_hip_target[1], 1.10f, 1e-5f);
  EXPECT_NEAR(out.tau_wheel[0], 0.0f, 1e-4f);
  EXPECT_NEAR(out.tau_wheel[1], -4.1633f, 1e-4f);
}

TEST(RlChassisController, SafetyFaultLatchesZeroTorqueUntilDeadmanReleased) {
  auto params = control::PresetRlChassisParams(control::StandupMode::kRlUnifiedHeadless);
  control::RlChassisController ctrl(params);
  MockPolicy policy{};
  policy.next_action = {0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 0.5f};

  auto st = MakeNominalState(params);
  control::RlChassisCommand cmd{0.0f, 0.0f, 0.0f, true};

  auto out1 = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  EXPECT_EQ(out1.mode, control::RlMode::kSoftStart);
  EXPECT_GT(std::fabs(out1.tau_wheel[0]), 0.0f);

  // 起身阶段超过 30 deg (up_z = 0.80 < 0.866) 即刻触发 TILT_EXCEEDED
  st.up_in_body = {0.60f, 0.0f, 0.80f};
  auto out_fault = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  EXPECT_EQ(out_fault.mode, control::RlMode::kFault);
  EXPECT_EQ(out_fault.fault, control::RlFault::kTiltExceeded);
  EXPECT_FLOAT_EQ(out_fault.hip_kp, 0.0f);
  EXPECT_FLOAT_EQ(out_fault.hip_kd, 0.0f);
  for (float t : out_fault.tau_hip) EXPECT_FLOAT_EQ(t, 0.0f);
  for (float t : out_fault.tau_wheel) EXPECT_FLOAT_EQ(t, 0.0f);

  st.up_in_body = {0.0f, 0.0f, 1.0f};
  auto out_latched = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  EXPECT_EQ(out_latched.mode, control::RlMode::kFault);
  EXPECT_FLOAT_EQ(out_latched.tau_wheel[0], 0.0f);

  cmd.enabled = false;
  auto out_dis = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  EXPECT_EQ(out_dis.mode, control::RlMode::kDisabled);
  EXPECT_EQ(out_dis.fault, control::RlFault::kNone);

  cmd.enabled = true;
  auto out_restart = ctrl.Step(st, cmd, &MockPolicy::Infer, &policy);
  EXPECT_EQ(out_restart.mode, control::RlMode::kSoftStart);
}

TEST(RlChassisController, Route1UnifiedHeadlessCrouchRampCommandHoldAndWheelAssist) {
  auto params = control::PresetRlChassisParams(control::StandupMode::kRlUnifiedHeadless);
  params.torque_scale = 0.5f;
  control::RlChassisController ctrl(params);

  W8A16PolicyBinding w8a16{&control::kW8A16StandFlatV6Headless};
  auto st = MakeNominalState(params);
  // 从深度收腿姿态起步
  st.q_hip = {-0.30f, 0.50f, -0.30f, 0.50f};
  st.up_in_body = {-0.05f, 0.0f, 0.9987f};
  control::RlChassisCommand cmd{0.6f, 0.8f, 0.04f, true};

  // t=0: 启动，cmd 被清零 (t < 1.20s)，lift 限幅生效，wheel assist 注入，torque_scale=0.5
  const auto out0 = ctrl.Step(st, cmd, &W8A16PolicyBinding::Infer, &w8a16);
  EXPECT_EQ(out0.mode, control::RlMode::kSoftStart);
  EXPECT_FALSE(out0.force_pure_torque);
  EXPECT_TRUE(out0.policy_updated);
  EXPECT_NEAR(out0.hip_kd, 2.6f * 0.24f * 0.5f, 1e-4f);
  EXPECT_NEAR(out0.tau_hip_ff[0], params.hip_ff[0] * 0.35f * 0.5f, 1e-3f);

  // 运行 700 拍 = 1.40 s，经历 crouch_ramp (0.90s)、command hold (1.20s) 与 wheel assist fade (1.40s)
  control::RlChassisOutput out_end{};
  for (int tick = 1; tick <= 705; ++tick) {
    st.q_hip = params.actor_nom_hips;
    st.up_in_body = {0.0f, 0.0f, 1.0f};
    out_end = ctrl.Step(st, cmd, &W8A16PolicyBinding::Infer, &w8a16);
    ASSERT_NE(out_end.mode, control::RlMode::kFault);
  }
  EXPECT_EQ(out_end.mode, control::RlMode::kActive);
  EXPECT_NEAR(out_end.hip_kd, 2.6f * 0.5f, 1e-4f);
  EXPECT_NEAR(out_end.hip_kp, 80.0f * 0.5f, 1e-4f);
  EXPECT_GT(w8a16.call_count, 65);
}

TEST(RlChassisController, Route2LqrHeadlessStandupBlendAndActiveHandoff) {
  auto params = control::PresetRlChassisParams(control::StandupMode::kLqrHeadless);
  params.torque_scale = 1.0f;
  params.standup_timeout_s = 3.0f;
  control::RlChassisController ctrl(params);

  W8A16PolicyBinding w8a16{&control::kW8A16StandFlatV6Headless};
  auto st = MakeNominalState(params);
  st.q_hip = {0.425f, -0.225f, 0.425f, -0.225f};
  control::RlChassisCommand cmd{0.4f, 0.0f, 0.0f, true};

  bool saw_lqr_pure_torque = false;
  bool saw_blend = false;
  bool reached_active = false;

  // 跑 1000 拍 (2.0 s @ 500 Hz)：1.15s ramp + 0.30s dwell + 0.20s blend = ~1.66s 完成交接
  for (int tick = 0; tick < 1000; ++tick) {
    const auto out = ctrl.Step(st, cmd, &W8A16PolicyBinding::Infer, &w8a16);
    ASSERT_NE(out.mode, control::RlMode::kFault) << "fault=" << control::RlFaultName(out.fault);
    if (out.mode == control::RlMode::kSoftStart && out.force_pure_torque && !out.lqr_blending) {
      saw_lqr_pure_torque = true;
    }
    if (out.lqr_blending) {
      EXPECT_TRUE(out.force_pure_torque);
      saw_blend = true;
    }
    if (out.mode == control::RlMode::kActive) {
      EXPECT_FALSE(out.force_pure_torque);
      reached_active = true;
      break;
    }
  }

  EXPECT_TRUE(saw_lqr_pure_torque);
  EXPECT_TRUE(saw_blend);
  EXPECT_TRUE(reached_active);
  EXPECT_GE(w8a16.call_count, 10);
}

TEST(RlChassisController, Route2StandupTimeoutTriggersFault) {
  auto params = control::PresetRlChassisParams(control::StandupMode::kLqrHeadless);
  params.standup_timeout_s = 0.20f;
  control::RlChassisController ctrl(params);

  MockPolicy mock{};
  auto st = MakeNominalState(params);
  // 持续保持高姿态误差使 LQR 就绪门限无法通过
  st.q_hip = {0.10f, 0.10f, 0.10f, 0.10f};
  control::RlChassisCommand cmd{0.0f, 0.0f, 0.0f, true};

  control::RlChassisOutput out{};
  for (int tick = 0; tick < 150; ++tick) {
    out = ctrl.Step(st, cmd, &MockPolicy::Infer, &mock);
    if (out.mode == control::RlMode::kFault) break;
  }
  EXPECT_EQ(out.mode, control::RlMode::kFault);
  EXPECT_EQ(out.fault, control::RlFault::kStandupTimeout);
  for (float t : out.tau_hip) EXPECT_FLOAT_EQ(t, 0.0f);
  for (float t : out.tau_wheel) EXPECT_FLOAT_EQ(t, 0.0f);
}

TEST(RlChassisController, V63InnerHipGuardAcceptsDeepCrouchAndFaultsAtBoundaries) {
  auto params = control::PresetRlChassisParams(control::StandupMode::kRlUnifiedHeadless);
  control::RlChassisController ctrl(params);
  MockPolicy mock{};
  control::RlChassisCommand cmd{0.0f, 0.0f, 0.0f, true};

  // 允许深蹲姿势（|q|<0.80 且前后差 diff=-1.05 严格在 (-1.16, 1.06) 内）
  auto st_crouch = MakeNominalState(params);
  st_crouch.q_hip = {-0.425f, 0.625f, -0.425f, 0.625f};
  auto out_ok = ctrl.Step(st_crouch, cmd, &MockPolicy::Infer, &mock);
  EXPECT_EQ(out_ok.mode, control::RlMode::kSoftStart);
  EXPECT_EQ(out_ok.fault, control::RlFault::kNone);

  // 单关节恰好到达 0.80 rad 立即触发关节保护
  ctrl.Reset();
  auto st_angle = MakeNominalState(params);
  st_angle.q_hip = {0.80f, -0.20f, 0.425f, -0.225f};
  auto out_angle = ctrl.Step(st_angle, cmd, &MockPolicy::Infer, &mock);
  EXPECT_EQ(out_angle.mode, control::RlMode::kFault);
  EXPECT_EQ(out_angle.fault, control::RlFault::kJointLimitExceeded);

  // 同侧前后差到达 -1.16 rad 立即触发保护
  ctrl.Reset();
  auto st_neg_diff = MakeNominalState(params);
  st_neg_diff.q_hip = {-0.60f, 0.56f, 0.425f, -0.225f};
  auto out_neg = ctrl.Step(st_neg_diff, cmd, &MockPolicy::Infer, &mock);
  EXPECT_EQ(out_neg.mode, control::RlMode::kFault);
  EXPECT_EQ(out_neg.fault, control::RlFault::kJointLimitExceeded);

  // 同侧前后差到达 +1.06 rad 立即触发保护
  ctrl.Reset();
  auto st_pos_diff = MakeNominalState(params);
  st_pos_diff.q_hip = {0.60f, -0.46f, 0.425f, -0.225f};
  auto out_pos = ctrl.Step(st_pos_diff, cmd, &MockPolicy::Infer, &mock);
  EXPECT_EQ(out_pos.mode, control::RlMode::kFault);
  EXPECT_EQ(out_pos.fault, control::RlFault::kJointLimitExceeded);
}

TEST(RlChassisController, NonFiniteSensorAndInferenceOutputsTriggerImmediateZeroTorqueFault) {
  const auto params = control::PresetRlChassisParams(control::StandupMode::kRlUnifiedHeadless);
  control::RlChassisController ctrl(params);
  MockPolicy mock{};
  control::RlChassisCommand cmd{0.0f, 0.0f, 0.0f, true};

  auto st_gyro = MakeNominalState(params);
  st_gyro.gyro_body[1] = std::numeric_limits<float>::quiet_NaN();
  auto out = ctrl.Step(st_gyro, cmd, &MockPolicy::Infer, &mock);
  EXPECT_EQ(out.mode, control::RlMode::kFault);
  EXPECT_EQ(out.fault, control::RlFault::kTiltExceeded);
  for (float t : out.tau_hip) EXPECT_FLOAT_EQ(t, 0.0f);
  for (float t : out.tau_wheel) EXPECT_FLOAT_EQ(t, 0.0f);

  ctrl.Reset();
  auto st_up = MakeNominalState(params);
  st_up.up_in_body[0] = std::numeric_limits<float>::infinity();
  out = ctrl.Step(st_up, cmd, &MockPolicy::Infer, &mock);
  EXPECT_EQ(out.mode, control::RlMode::kFault);
  EXPECT_EQ(out.fault, control::RlFault::kTiltExceeded);

  ctrl.Reset();
  auto st_whl = MakeNominalState(params);
  st_whl.dq_wheel[0] = std::numeric_limits<float>::quiet_NaN();
  out = ctrl.Step(st_whl, cmd, &MockPolicy::Infer, &mock);
  EXPECT_EQ(out.mode, control::RlMode::kFault);
  EXPECT_EQ(out.fault, control::RlFault::kJointLimitExceeded);

  ctrl.Reset();
  auto st_ok = MakeNominalState(params);
  mock.next_action = {0.0f, std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f, 0.0f, 0.0f};
  out = ctrl.Step(st_ok, cmd, &MockPolicy::Infer, &mock);
  EXPECT_EQ(out.mode, control::RlMode::kFault);
  EXPECT_EQ(out.fault, control::RlFault::kInferenceFailed);
  for (float t : out.tau_hip) EXPECT_FLOAT_EQ(t, 0.0f);
  for (float t : out.tau_wheel) EXPECT_FLOAT_EQ(t, 0.0f);
}

TEST(RlChassisController, Route2RecordsInvertedAppliedLimitedAndScaledTorqueIntoWalkHistory) {
  auto params = control::PresetRlChassisParams(control::StandupMode::kLqrHeadless);
  params.torque_scale = 0.5f;
  params.hw_hip_torque_limit = 5.0f;
  params.standup_timeout_s = 3.0f;
  control::RlChassisController ctrl(params);

  MockPolicy mock{};
  mock.next_action = {0.9f, -0.9f, 0.9f, -0.9f, 0.8f, -0.8f};

  auto st = MakeNominalState(params);
  st.q_hip = {0.425f, -0.225f, 0.425f, -0.225f};
  control::RlChassisCommand cmd{0.0f, 0.0f, 0.0f, true};

  control::RlChassisOutput prev_50hz_out{};
  bool verified_first_blend_obs = false;
  bool verified_mid_blend_obs = false;
  bool verified_first_active_obs = false;
  bool reached_active = false;
  bool prev_in_blend = false;

  for (int tick = 0; tick < 1000; ++tick) {
    const auto out = ctrl.Step(st, cmd, &MockPolicy::Infer, &mock);
    ASSERT_NE(out.mode, control::RlMode::kFault);

    if (out.policy_updated) {
      // 由上一 50 Hz 周期实际限幅+缩放后输出反推预期 last_action
      std::array<float, 6> expected_last{};
      for (std::size_t i = 0; i < 4; ++i) {
        const float res = (prev_50hz_out.tau_hip[i] - params.hip_ff[i]) / params.hip_kp +
                          (st.q_hip[i] - params.actor_nom_hips[i]);
        expected_last[i] = std::clamp(res / params.hip_span, -1.0f, 1.0f);
      }
      for (std::size_t j = 0; j < 2; ++j) {
        expected_last[4u + j] =
            std::clamp(prev_50hz_out.tau_wheel[j] / params.model_wheel_cmd_scale, -1.0f, 1.0f);
      }

      ASSERT_EQ(mock.last_obs.size(), 145u);
      for (std::size_t i = 0; i < 6; ++i) {
        EXPECT_NEAR(mock.last_obs[4u * 29u + 23u + i], expected_last[i], 1e-4f);
      }

      if (out.lqr_blending && !prev_in_blend) {
        verified_first_blend_obs = true;
      } else if (out.lqr_blending) {
        // 交接期内绝不可直接写入未限幅的 raw actor action (0.9)
        EXPECT_LT(std::fabs(mock.last_obs[4u * 29u + 23u]), 0.35f);
        verified_mid_blend_obs = true;
      } else if (out.mode == control::RlMode::kActive && !verified_first_active_obs) {
        EXPECT_LT(std::fabs(mock.last_obs[4u * 29u + 23u]), 0.35f);
        verified_first_active_obs = true;
        reached_active = true;
        break;
      }
    }

    if ((tick % 10) == 0) {
      prev_50hz_out = out;
    }
    prev_in_blend = out.lqr_blending;
  }

  EXPECT_TRUE(verified_first_blend_obs);
  EXPECT_TRUE(verified_mid_blend_obs);
  EXPECT_TRUE(verified_first_active_obs);
  EXPECT_TRUE(reached_active);
}

TEST(RlChassisController, PublicValidateStateRejectsBoundariesAndNonFiniteBeforeStep) {
  const auto params = control::PresetRlChassisParams(control::StandupMode::kRlUnifiedHeadless);
  control::RlChassisController ctrl(params);

  auto st_ok = MakeNominalState(params);
  EXPECT_EQ(ctrl.ValidateState(st_ok, true), control::RlFault::kNone);

  auto st_angle = st_ok;
  st_angle.q_hip[0] = 0.80f;
  EXPECT_EQ(ctrl.ValidateState(st_angle, true), control::RlFault::kJointLimitExceeded);

  auto st_neg_diff = st_ok;
  st_neg_diff.q_hip[0] = -0.60f;
  st_neg_diff.q_hip[1] = 0.56f;
  EXPECT_EQ(ctrl.ValidateState(st_neg_diff, true), control::RlFault::kJointLimitExceeded);

  auto st_pos_diff = st_ok;
  st_pos_diff.q_hip[0] = 0.60f;
  st_pos_diff.q_hip[1] = -0.46f;
  EXPECT_EQ(ctrl.ValidateState(st_pos_diff, true), control::RlFault::kJointLimitExceeded);

  auto st_nan = st_ok;
  st_nan.up_in_body[1] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_EQ(ctrl.ValidateState(st_nan, true), control::RlFault::kTiltExceeded);
}

TEST(RlChassisController, TiltSemanticsStrictInStartupAndRelaxedInActive) {
  auto params = control::PresetRlChassisParams(control::StandupMode::kRlUnifiedHeadless);
  params.start_min_up_z = 0.940f;
  params.run_min_up_z = 0.800f;
  control::RlChassisController ctrl(params);

  auto st_0870 = MakeNominalState(params);
  st_0870.up_in_body = {std::sqrt(1.0f - 0.870f * 0.870f), 0.0f, 0.870f};
  EXPECT_EQ(ctrl.ValidateState(st_0870, true), control::RlFault::kTiltExceeded);
  EXPECT_EQ(ctrl.ValidateState(st_0870, false), control::RlFault::kNone);

  auto st_0799 = st_0870;
  st_0799.up_in_body = {std::sqrt(1.0f - 0.799f * 0.799f), 0.0f, 0.799f};
  EXPECT_EQ(ctrl.ValidateState(st_0799, false), control::RlFault::kTiltExceeded);
}

TEST(RlChassisController, ForceFaultLatchesExplicitCanTxFailed) {
  const auto params = control::PresetRlChassisParams(control::StandupMode::kRlUnifiedHeadless);
  control::RlChassisController ctrl(params);

  ctrl.ForceFault(control::RlFault::kCanTxFailed);
  EXPECT_EQ(ctrl.Mode(), control::RlMode::kFault);
  EXPECT_EQ(ctrl.Fault(), control::RlFault::kCanTxFailed);
  EXPECT_STREQ(control::RlFaultName(control::RlFault::kCanTxFailed), "CanTxFailed");

  MockPolicy mock{};
  const auto st = MakeNominalState(params);
  const control::RlChassisCommand cmd{0.0f, 0.0f, 0.0f, true};
  const auto out = ctrl.Step(st, cmd, &MockPolicy::Infer, &mock);
  EXPECT_EQ(out.mode, control::RlMode::kFault);
  EXPECT_EQ(out.fault, control::RlFault::kCanTxFailed);
  for (float t : out.tau_hip) EXPECT_FLOAT_EQ(t, 0.0f);
  for (float t : out.tau_wheel) EXPECT_FLOAT_EQ(t, 0.0f);
}

namespace {
using control::RlFault;
using control::RlMode;
using control::StandupMode;
constexpr control::RlChassisCommand kEnabled{0, 0, 0, true};
void ExpectStopped(const control::RlChassisOutput& out, RlFault reason) {
  EXPECT_EQ(out.mode, RlMode::kFault);
  EXPECT_EQ(out.fault, reason);
  EXPECT_FALSE(out.policy_updated);
  for (float v : out.tau_hip) EXPECT_EQ(v, 0);
  for (float v : out.tau_hip_ff) EXPECT_EQ(v, 0);
  for (float v : out.tau_wheel) EXPECT_EQ(v, 0);
  EXPECT_EQ(out.hip_kp, 0);
  EXPECT_EQ(out.hip_kd, 0);
}
}  // namespace

TEST(StandGuard, IncidentCannotReachInferenceEvenIfAngleGuardIsWider) {
  for (auto route : {StandupMode::kRlUnifiedHeadless, StandupMode::kRlUnifiedFull,
                     StandupMode::kLqrHeadless, StandupMode::kLqrToRlFull,
                     StandupMode::kLegacyDirect}) {
    auto p = control::PresetRlChassisParams(route);
    auto st = MakeNominalState(p);
    st.q_hip = {0.724f, 1.188f, 0.724f, 1.189f};
    st.up_in_body = {0.034243975f, 0.009464322f, 0.99936867f};
    st.gyro_body = {0.003f, -0.008f, 0.005f};
    for (float max_q : {0.8f, 1.35f}) {
      p.hard_hip_angle_limit = max_q;
      control::RlChassisController c(p);
      W8A16PolicyBinding policy{};
      const auto reason = max_q < 1 ? RlFault::kJointLimitExceeded : RlFault::kStartSwing;
      ExpectStopped(c.Step(st, kEnabled, &policy.Infer, &policy), reason);
      ExpectStopped(c.Step(MakeNominalState(p), kEnabled, &policy.Infer, &policy), reason);
      EXPECT_EQ(policy.call_count, 0);
    }
  }
}

TEST(StandGuard, StartPoseAndMotionAreDistinctFromHardGuard) {
  control::RlChassisController c;
  auto s = MakeNominalState(c.Params());
  for (float fold : {0.f, 0.55f, 0.70f, 0.85f}) {
    s.q_hip = {0.425f-fold, -0.225f+fold, 0.425f-fold, -0.225f+fold};
    EXPECT_EQ(c.ValidateStart(s), RlFault::kNone);
  }
  s.q_hip = {0.10f, 0.10f, 0.10f, 0.10f};
  EXPECT_EQ(c.ValidateStart(s), RlFault::kStartFold);
  s.q_hip = {0.21f, 0.66f, 0.21f, 0.66f};
  EXPECT_EQ(c.ValidateStart(s), RlFault::kStartSwing);
  s.q_hip = {-0.125f, 0.325f, -0.225f, 0.425f};
  EXPECT_EQ(c.ValidateStart(s), RlFault::kStartAsymmetry);
  EXPECT_EQ(c.ValidateState(s, true), RlFault::kNone);
  s.dq_hip[1] = 0.51f;
  EXPECT_FALSE(c.Quiet(s));
  s.dq_hip[1] = 0.f;
  s.dq_wheel[0] = -3.01f;
  EXPECT_FALSE(c.Quiet(s));
}

namespace {
control::RlChassisParams P2StandParams() {
  auto p = control::PresetRlChassisParams(StandupMode::kRlUnifiedHeadless);
  p.start_min_up_z = 0.94f;
  p.run_min_up_z = 0.8f;
  p.hw_hip_torque_limit = 12.5f;
  p.hw_wheel_torque_limit = 3.0f;
  p.standup_timeout_s = 3.0f;
  return p;
}

void ExpectP2StartRejection(const control::RlChassisState& state, RlFault reason,
                            const char* name, int code) {
  control::RlChassisController c(P2StandParams());
  W8A16PolicyBinding policy{};
  const auto fault = c.ValidateStart(state);
  ASSERT_EQ(fault, reason);
  // rl status/dump use the name. Arm and timed-run ACKs carry the code in result_i16[0].
  EXPECT_STREQ(control::RlFaultName(fault), name);
  EXPECT_EQ(static_cast<int>(fault), code);
  ExpectStopped(c.Step(state, kEnabled, &policy.Infer, &policy), reason);
  ExpectStopped(c.Step(MakeNominalState(c.Params()), kEnabled, &policy.Infer, &policy), reason);
  EXPECT_EQ(policy.call_count, 0);
}
}  // namespace

TEST(StandGuard, P2ShallowCrouchRejectsSettledTiltBeforeInference) {
  control::RlChassisController c(P2StandParams());
  auto s = MakeNominalState(c.Params());
  // Isolate the reported up_z range with an otherwise admissible XML fold of 0.55.
  s.q_hip = {-0.125f, 0.325f, -0.125f, 0.325f};
  for (float z : {0.9316f, 0.9350f, std::nextafter(0.94f, 0.f)}) {
    SCOPED_TRACE(z);
    s.up_in_body = {-std::sqrt(1.f - z * z), 0.f, z};
    EXPECT_EQ(c.ValidateState(s, false), RlFault::kNone);
    ExpectP2StartRejection(s, RlFault::kTiltExceeded, "TILT_EXCEEDED", 4);
  }
  s.up_in_body = {-std::sqrt(1.f - 0.94f * 0.94f), 0.f, 0.94f};
  EXPECT_EQ(c.ValidateStart(s), RlFault::kNone);
}

TEST(StandGuard, P2DeepCrouchRejectsSettledFoldBeforeInference) {
  control::RlChassisController c(P2StandParams());
  auto s = MakeNominalState(c.Params());
  s.up_in_body = {-std::sqrt(1.f - 0.998f * 0.998f), 0.f, 0.998f};
  // RL replay, nominal fold 0.85. Settled folds are 0.860775 and 0.861325 rad.
  s.q_hip = {-0.44035f, 0.63120f, -0.44034f, 0.63231f};
  ASSERT_EQ(c.ValidateState(s, true), RlFault::kNone);
  ExpectP2StartRejection(s, RlFault::kStartFold, "START_FOLD", 10);

  // Keep the other leg at the inclusive 0.86 boundary to exercise both sides.
  const std::array<float, 4> at_limit{-0.435f, 0.635f, -0.435f, 0.635f};
  s.q_hip = at_limit;
  ASSERT_EQ(c.ValidateStart(s), RlFault::kNone);
  for (unsigned i : {0U, 2U}) {
    for (float fold : {std::nextafter(0.86f, 1.f), 0.8607f, 0.8615f}) {
      SCOPED_TRACE(i);
      SCOPED_TRACE(fold);
      s.q_hip = at_limit;
      s.q_hip[i] = 0.425f - fold;
      s.q_hip[i + 1] = -0.225f + fold;
      ASSERT_EQ(c.ValidateState(s, true), RlFault::kNone);
      ExpectP2StartRejection(s, RlFault::kStartFold, "START_FOLD", 10);
    }
  }
}

TEST(StandGuard, P2TiltBoundariesAndFeedbackLossCutTorqueWithinStep) {
  const auto p = P2StandParams();
  for (bool active : {false, true}) {
    for (auto fault : {RlFault::kHipTimeout, RlFault::kWheelTimeout,
                       RlFault::kImuTimeout, RlFault::kTiltExceeded, RlFault::kJointLimitExceeded}) {
      auto s = MakeNominalState(p);
      control::RlChassisController c(p);
      MockPolicy m;
      m.next_action[4] = 1;
      for (int i = 0; i < (active ? 705 : 1); ++i) c.Step(s, kEnabled, &m.Infer, &m);
      ASSERT_EQ(c.Mode(), active ? RlMode::kActive : RlMode::kSoftStart);
      s.up_in_body[2] = active ? 0.80f : 0.94f;
      EXPECT_EQ(c.ValidateState(s, !active), RlFault::kNone);
      s.up_in_body[2] = std::nextafter(s.up_in_body[2], 0.f);
      EXPECT_EQ(c.ValidateState(s, !active), RlFault::kTiltExceeded);
      s.up_in_body[2] = fault == RlFault::kTiltExceeded ? -0.99912f : 1.0f;
      if (fault == RlFault::kJointLimitExceeded) s.q_hip[3] = -0.80f;
      s.hips_online = fault != RlFault::kHipTimeout;
      s.wheels_online = fault != RlFault::kWheelTimeout;
      s.imu_online = fault != RlFault::kImuTimeout;
      const int count = m.call_count;
      ExpectStopped(c.Step(s, kEnabled, &m.Infer, &m), fault);
      ExpectStopped(c.Step(MakeNominalState(p), kEnabled, &m.Infer, &m), fault);
      EXPECT_EQ(count, m.call_count);
    }
  }
}

TEST(StandGuard, TimerAloneNeverHandoffsAndTimeoutStops) {
  for (auto route : {StandupMode::kRlUnifiedHeadless, StandupMode::kRlUnifiedFull,
                     StandupMode::kLegacyDirect}) {
    auto p = control::PresetRlChassisParams(route);
    p.standup_timeout_s = 1.60f;
    control::RlChassisController c(p);
    MockPolicy m;
    auto s = MakeNominalState(p);
    for (int i = 0; i < 800; ++i) {
      if (i == 2) s.dq_wheel[0] = 5.0f;
      ASSERT_EQ(c.Step(s, kEnabled, &m.Infer, &m).mode, RlMode::kSoftStart);
    }
    ExpectStopped(c.Step(s, kEnabled, &m.Infer, &m), RlFault::kStandupTimeout);
  }
}

TEST(StandGuard, ContinuousStabilityRequiredAndMotionCommandHeld) {
  control::RlChassisController c;
  MockPolicy m;
  auto s = MakeNominalState(c.Params());
  control::RlChassisCommand cmd{0.5f, 0.4f, 0.01f, true};
  for (int i = 0; i < 850; ++i) {
    s.gyro_body[1] = i == 700 ? 0.6f : 0.0f;
    ASSERT_EQ(c.Step(s, cmd, &m.Infer, &m).mode, RlMode::kSoftStart);
    EXPECT_EQ(m.last_obs[4*29+6], 0.f);
  }
  EXPECT_EQ(c.Step(s, cmd, &m.Infer, &m).mode, RlMode::kActive);
  EXPECT_FLOAT_EQ(m.last_obs[4*29+6], 0.5f);
}

TEST(StandGuard, StartWindowNeedsDistinctRoundsNoHeartbeatOrStaleReuse) {
  mc02_rl::StartWindow w;
  mc02_rl::HipCounts counts{1,1,1,1};
  mc02_rl::HipRoutes buses{1,1,1,1};
  auto sample = [&](unsigned ms, bool valid = true) { w.Observe(ms, 9, counts, buses, {}, valid); };
  for (unsigned i = 0; i <= 32; i += 2) sample(i);
  EXPECT_FALSE(w.Ready(32, 9));
  counts = {2,2,2,1}; sample(34);
  EXPECT_EQ(w.Rounds(), 1u);
  counts[3] = 2; sample(36);
  counts.fill(3); sample(38);
  EXPECT_TRUE(w.Ready(38, 9));
  EXPECT_FALSE(w.Ready(38, 10));
  EXPECT_FALSE(w.Ready(45, 9));
  buses[0] = 0; sample(40);
  EXPECT_FALSE(w.Ready(40, 9));
  sample(42, false);
  EXPECT_EQ(w.Rounds(), 0u);
  for (unsigned i = 44; i < 200; i += 2) sample(i);
  EXPECT_FALSE(w.Ready(200, 9));
}

TEST(StandGuard, TraceWrapsInChronologicalOrderAndDiagnosticCommandsCannotDrive) {
  mc02_rl::TraceIndex<3> ring;
  std::array<int, 3> buf{};
  for (int i=0;i<8;++i) buf[ring.Push()] = i;
  ASSERT_EQ(ring.Size(), 3U);
  for (unsigned i=0;i<3;++i) EXPECT_EQ(buf[ring.At(i)], 5 + static_cast<int>(i));
  for (auto name : {"m3508", "m2006", "wheels", "chassistest", "fric", "loader", "fricramp"})
    EXPECT_FALSE(mc02_rl::NonDrivingDiagnostic(name, "0", "ping"));
  EXPECT_FALSE(mc02_rl::NonDrivingDiagnostic("mi", "home", "ping"));
  EXPECT_FALSE(mc02_rl::NonDrivingDiagnostic("dm", "4", "en"));
  EXPECT_TRUE(mc02_rl::NonDrivingDiagnostic("mi", "4", "ping"));
  EXPECT_TRUE(mc02_rl::NonDrivingDiagnostic("send0", "", ""));
}

TEST(StandGuard, HeartbeatMaskCannotOverrideSensorAge) {
  control::RlChassisController c;
  for (unsigned axis = 0; axis < 7; ++axis) {
    for (bool running : {false, true}) {
      auto st = MakeNominalState(c.Params());
      std::array<std::uint8_t, 7> ages{};
      ages[axis] = axis < 4 && !running ? 48 : 20;
      mc02_rl::ApplyFeedbackAges(st, ages, running);
      EXPECT_EQ(c.ValidateState(st, true), RlFault::kNone);
      ++ages[axis];
      mc02_rl::ApplyFeedbackAges(st, ages, running);
      EXPECT_EQ(c.ValidateState(st, true), axis < 4 ? RlFault::kHipTimeout :
                axis < 6 ? RlFault::kWheelTimeout : RlFault::kImuTimeout);
    }
  }
}

TEST(StandGuard, TraceTermsRecoverUnclippedControllerAndWheelAssist) {
  control::RlChassisController c;
  auto st = MakeNominalState(c.Params());
  st.q_hip = {-.125f,.325f,-.125f,.325f};
  MockPolicy m;
  m.next_action = {1.f,-1.f,1.f,-1.f,-1.f,-1.f};
  const auto out = c.Step(st, kEnabled, &m.Infer, &m);
  ASSERT_EQ(out.mode, RlMode::kSoftStart);
  EXPECT_NEAR(out.terms.wheel_assist, -1.08f, 1e-5f);
  EXPECT_NEAR(out.terms.before_limit[4], -5.28f, 1e-5f);
  for (unsigned i=0;i<4;++i) {
    EXPECT_NEAR(out.terms.pd[i]+out.terms.bias[i],out.terms.before_limit[i],1e-5f);
    EXPECT_GT(std::abs(out.terms.before_limit[i]), std::abs(out.tau_hip[i]));
  }
}
