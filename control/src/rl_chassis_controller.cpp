#include "control/rl_chassis_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace control {
namespace {

float Sanitize(float x) { return std::isfinite(x) ? x : 0.0f; }

float Clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

float SignNonZero(float x) {
  if (x > 0.0f) return 1.0f;
  if (x < 0.0f) return -1.0f;
  return 0.0f;
}

}  // namespace

RlChassisParams PresetRlChassisParams(RlModelKind kind) {
  RlChassisParams p{};
  p.model_kind = kind;
  if (kind == RlModelKind::kFullVehicle) {
    // 严格对应 balance_full_vehicle_description/training/full_vehicle_env.py (v3_1_springless)
    p.envelope_mode = RlEnvelopeMode::kLinearSymmetric;
    p.nom_hips = {0.42463930f, -0.22568461f, 0.42415699f, -0.22522276f};
    p.hip_ff = {2.4989f, -10.2442f, 2.4989f, -10.2442f};
    p.hip_ff_dz_gain = 2.4f;
    p.hip_ff_dz_scale_min = 0.70f;
    p.hip_ff_dz_scale_max = 1.30f;
    p.hip_kp = 80.0f;
    p.hip_kd = 2.6f;
    p.hip_span = 0.35f;
  } else {
    // 严格对应 balance_chassis_description/training/multiscene_env.py
    p.envelope_mode = RlEnvelopeMode::kDirectedCorner15;
    p.nom_hips = {0.425f, -0.225f, 0.425f, -0.225f};
    p.hip_ff = {5.2003270f, -5.7378668f, 5.1966265f, -5.7237352f};
    p.hip_ff_dz_gain = 0.0f;
    p.hip_ff_dz_scale_min = 0.70f;
    p.hip_ff_dz_scale_max = 1.30f;
    p.hip_kp = 45.0f;
    p.hip_kd = 1.4f;
    p.hip_span = 0.45f;
  }
  return p;
}

std::size_t RlFrameDim(RlModelKind kind) {
  return kind == RlModelKind::kFullVehicle ? kRlFullFrameDim : kRlChassisFrameDim;
}

std::size_t RlObsDim(RlModelKind kind) {
  return kRlHistoryLen * RlFrameDim(kind);
}

const char* RlModelKindName(RlModelKind kind) {
  return kind == RlModelKind::kFullVehicle ? "full_actor(145D)" : "chassis_actor(125D)";
}

const char* RlModeName(RlMode mode) {
  switch (mode) {
    case RlMode::kDisabled:
      return "DISABLED";
    case RlMode::kSoftStart:
      return "SOFT_START";
    case RlMode::kActive:
      return "ACTIVE";
    case RlMode::kFault:
      return "FAULT";
  }
  return "UNKNOWN";
}

const char* RlFaultName(RlFault fault) {
  switch (fault) {
    case RlFault::kNone:
      return "NONE";
    case RlFault::kImuTimeout:
      return "IMU_TIMEOUT";
    case RlFault::kHipTimeout:
      return "HIP_TIMEOUT";
    case RlFault::kWheelTimeout:
      return "WHEEL_TIMEOUT";
    case RlFault::kTiltExceeded:
      return "TILT_EXCEEDED";
    case RlFault::kJointLimitExceeded:
      return "JOINT_LIMIT";
    case RlFault::kInferenceFailed:
      return "INFER_FAILED";
  }
  return "UNKNOWN";
}

RlChassisController::RlChassisController(const RlChassisParams& params) : params_(params) {
  params_.torque_scale = Clamp(Sanitize(params_.torque_scale), 0.0f, 1.0f);
  if (params_.policy_decimation == 0u) {
    params_.policy_decimation = 1u;
  }
  Reset();
}

void RlChassisController::Reset() {
  mode_ = RlMode::kDisabled;
  fault_ = RlFault::kNone;
  history_initialized_ = false;
  decimation_counter_ = 0;
  soft_start_counter_ = 0;
  policy_steps_ = 0;
  q_start_ = params_.nom_hips;
  last_action_.fill(0.0f);
  obs_history_.fill(0.0f);
}

void RlChassisController::SetParams(const RlChassisParams& params) {
  params_ = params;
  params_.torque_scale = Clamp(Sanitize(params_.torque_scale), 0.0f, 1.0f);
  if (params_.policy_decimation == 0u) {
    params_.policy_decimation = 1u;
  }
  Reset();
}

void RlChassisController::SetTorqueScale(float scale) {
  params_.torque_scale = Clamp(Sanitize(scale), 0.0f, 1.0f);
}

std::size_t RlChassisController::BuildSingleFrame(
    const RlChassisState& state, const RlChassisCommand& cmd,
    const std::array<float, kRlActionDim>& last_action,
    std::array<float, kRlFullFrameDim>& frame_out) const {
  frame_out.fill(0.0f);

  const float vx = Clamp(Sanitize(cmd.vx), -params_.max_cmd_vx, params_.max_cmd_vx);
  const float wz = Clamp(Sanitize(cmd.wz), -params_.max_cmd_wz, params_.max_cmd_wz);
  const float dz = Clamp(Sanitize(cmd.dz), params_.min_cmd_dz, params_.max_cmd_dz);

  // [0..2]: 机体系陀螺仪角速度 * 0.25
  frame_out[0] = Sanitize(state.gyro_body[0]) * 0.25f;
  frame_out[1] = Sanitize(state.gyro_body[1]) * 0.25f;
  frame_out[2] = Sanitize(state.gyro_body[2]) * 0.25f;

  // [3..5]: 世界系 +Z 轴在机体系下的投影（水平直立为 [0, 0, +1]）
  frame_out[3] = Sanitize(state.up_in_body[0]);
  frame_out[4] = Sanitize(state.up_in_body[1]);
  frame_out[5] = Sanitize(state.up_in_body[2]);

  // [6..8]: 归一化控制指令 [vx, wz * 0.5, dz * 10.0]
  frame_out[6] = vx;
  frame_out[7] = wz * 0.5f;
  frame_out[8] = dz * 10.0f;

  // [9..12]: 四髋关节角相对名义姿态的偏差 q_hip - nom_hips
  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    frame_out[9u + i] = Sanitize(state.q_hip[i]) - params_.nom_hips[i];
  }

  // [13..16]: 四髋关节角速度 * 0.12
  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    frame_out[13u + i] = Sanitize(state.dq_hip[i]) * 0.12f;
  }

  // [17..18]: 双轮输出轴角速度 * 0.05
  frame_out[17] = Sanitize(state.dq_wheel[0]) * 0.05f;
  frame_out[18] = Sanitize(state.dq_wheel[1]) * 0.05f;

  std::size_t idx = 19u;
  if (params_.model_kind == RlModelKind::kFullVehicle) {
    const float gyaw = state.gimbal_online ? Sanitize(state.gimbal_yaw) : 0.0f;
    const float gpitch = state.gimbal_online ? Sanitize(state.gimbal_pitch) : 0.0f;
    const float gdyaw = state.gimbal_online ? Sanitize(state.gimbal_yaw_rate) : 0.0f;
    frame_out[idx++] = std::sin(gyaw);
    frame_out[idx++] = std::cos(gyaw);
    frame_out[idx++] = gpitch * 2.0f;
    frame_out[idx++] = gdyaw * 0.20f;
  }

  // 末尾 6 维：上一策略步动作 last_action[0..5]
  for (std::size_t i = 0; i < kRlActionDim; ++i) {
    frame_out[idx++] = Sanitize(last_action[i]);
  }

  const float clip = params_.obs_clip > 0.0f ? params_.obs_clip : 20.0f;
  for (std::size_t i = 0; i < idx; ++i) {
    frame_out[i] = Clamp(Sanitize(frame_out[i]), -clip, clip);
  }
  return idx;
}

RlFault RlChassisController::CheckSafety(const RlChassisState& state, bool starting) const {
  if (!state.imu_online) {
    return RlFault::kImuTimeout;
  }
  if (!state.hips_online) {
    return RlFault::kHipTimeout;
  }
  if (!state.wheels_online) {
    return RlFault::kWheelTimeout;
  }

  const float up_z = Sanitize(state.up_in_body[2]);
  const float min_up_z = starting ? params_.start_min_up_z : params_.run_min_up_z;
  if (up_z < min_up_z) {
    return RlFault::kTiltExceeded;
  }

  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    if (!std::isfinite(state.q_hip[i]) || !std::isfinite(state.dq_hip[i])) {
      return RlFault::kJointLimitExceeded;
    }
    if (std::fabs(state.q_hip[i]) > params_.hard_hip_angle_limit) {
      return RlFault::kJointLimitExceeded;
    }
  }
  for (std::size_t leg = 0; leg < 2; ++leg) {
    const float diff = state.q_hip[2u * leg] - state.q_hip[2u * leg + 1u];
    if (diff < params_.hard_pair_diff_min || diff > params_.hard_pair_diff_max) {
      return RlFault::kJointLimitExceeded;
    }
  }
  return RlFault::kNone;
}

void RlChassisController::InitHistoryWithFrame(const std::array<float, kRlFullFrameDim>& frame,
                                               std::size_t frame_dim) {
  obs_history_.fill(0.0f);
  for (std::size_t h = 0; h < kRlHistoryLen; ++h) {
    std::memcpy(obs_history_.data() + h * frame_dim, frame.data(), frame_dim * sizeof(float));
  }
  history_initialized_ = true;
}

void RlChassisController::PushHistoryFrame(const std::array<float, kRlFullFrameDim>& frame,
                                           std::size_t frame_dim) {
  if (!history_initialized_) {
    InitHistoryWithFrame(frame, frame_dim);
    return;
  }
  // 最旧到最新排列 [t-4, t-3, t-2, t-1, t]：左移 4 帧，末尾写入当前帧
  std::memmove(obs_history_.data(), obs_history_.data() + frame_dim,
               (kRlHistoryLen - 1u) * frame_dim * sizeof(float));
  std::memcpy(obs_history_.data() + (kRlHistoryLen - 1u) * frame_dim, frame.data(),
              frame_dim * sizeof(float));
}

std::array<float, kRlNumHips> RlChassisController::ComputeHipTargets(
    const std::array<float, kRlActionDim>& action) const {
  std::array<float, kRlNumHips> q_des{};
  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    const float raw = params_.nom_hips[i] + params_.hip_span * Clamp(Sanitize(action[i]), -1.0f, 1.0f);
    q_des[i] = Clamp(raw, params_.hip_target_min, params_.hip_target_max);
  }

  // 左右腿分别施加前后髋角差非对称限幅 (front - rear ∈ [-1.20, +1.10])
  for (std::size_t leg = 0; leg < 2; ++leg) {
    const std::size_t f_idx = 2u * leg;
    const std::size_t r_idx = 2u * leg + 1u;
    const float mid = 0.5f * (q_des[f_idx] + q_des[r_idx]);
    const float diff =
        Clamp(q_des[f_idx] - q_des[r_idx], params_.pair_diff_min, params_.pair_diff_max);
    q_des[f_idx] = Clamp(mid + 0.5f * diff, params_.hip_target_min, params_.hip_target_max);
    q_des[r_idx] = Clamp(mid - 0.5f * diff, params_.hip_target_min, params_.hip_target_max);
  }
  return q_des;
}

RlChassisOutput RlChassisController::Step(const RlChassisState& state,
                                          const RlChassisCommand& cmd, RlInferFn infer_fn,
                                          void* infer_ctx) {
  RlChassisOutput out{};

  // 1. 使能键松开：无条件进入零力矩安全态，同时清除历史锁存的故障（允许重新按住 L1 解锁）
  if (!cmd.enabled) {
    mode_ = RlMode::kDisabled;
    fault_ = RlFault::kNone;
    history_initialized_ = false;
    decimation_counter_ = 0;
    soft_start_counter_ = 0;
    last_action_.fill(0.0f);
    out.mode = mode_;
    out.fault = fault_;
    return out;
  }

  // 2. 故障锁存期间保持严格零力矩，直到操作手先松开使能键
  if (mode_ == RlMode::kFault) {
    out.mode = mode_;
    out.fault = fault_;
    return out;
  }

  const bool starting = (mode_ == RlMode::kDisabled);
  const RlFault safety_fault = CheckSafety(state, starting);
  if (safety_fault != RlFault::kNone) {
    mode_ = RlMode::kFault;
    fault_ = safety_fault;
    out.mode = mode_;
    out.fault = fault_;
    return out;
  }

  // 3. 刚从 Disabled 进入使能：捕获起始关节角并重置 5 帧历史缓冲
  if (starting) {
    q_start_ = state.q_hip;
    last_action_.fill(0.0f);
    history_initialized_ = false;
    decimation_counter_ = 0;
    soft_start_counter_ = 0;
    mode_ = (params_.soft_start_steps > 0u) ? RlMode::kSoftStart : RlMode::kActive;
  }

  // 4. 50 Hz 策略推理节拍（第 0 拍立即推理，此后每 policy_decimation 拍推理一次）
  if (decimation_counter_ == 0u) {
    std::array<float, kRlFullFrameDim> frame{};
    const std::size_t fdim = BuildSingleFrame(state, cmd, last_action_, frame);
    if (!history_initialized_) {
      InitHistoryWithFrame(frame, fdim);
    } else {
      PushHistoryFrame(frame, fdim);
    }

    std::array<float, kRlActionDim> raw_action{};
    if (infer_fn == nullptr || !infer_fn(infer_ctx, obs_history_.data(), fdim * kRlHistoryLen, raw_action)) {
      mode_ = RlMode::kFault;
      fault_ = RlFault::kInferenceFailed;
      out.mode = mode_;
      out.fault = fault_;
      return out;
    }

    for (std::size_t i = 0; i < kRlActionDim; ++i) {
      last_action_[i] = Clamp(Sanitize(raw_action[i]), -1.0f, 1.0f);
    }
    ++policy_steps_;
    out.policy_updated = true;
  }
  decimation_counter_ = (decimation_counter_ + 1u) % params_.policy_decimation;

  // 5. 软启动插值因子 alpha ∈ [0, 1]
  float alpha = 1.0f;
  if (mode_ == RlMode::kSoftStart) {
    ++soft_start_counter_;
    if (soft_start_counter_ >= params_.soft_start_steps) {
      mode_ = RlMode::kActive;
      alpha = 1.0f;
    } else {
      alpha = static_cast<float>(soft_start_counter_) /
              static_cast<float>(params_.soft_start_steps);
    }
  }

  // 6. 500 Hz 内环关节目标角、阻抗参数与速度-力矩包络力矩计算
  const std::array<float, kRlNumHips> rl_q_des = ComputeHipTargets(last_action_);
  const float scale = Clamp(Sanitize(params_.torque_scale), 0.0f, 1.0f);
  const float dz_cmd = Clamp(Sanitize(cmd.dz), params_.min_cmd_dz, params_.max_cmd_dz);
  const float ff_dz_scale =
      (params_.hip_ff_dz_gain > 0.0f)
          ? Clamp(1.0f - params_.hip_ff_dz_gain * dz_cmd, params_.hip_ff_dz_scale_min,
                  params_.hip_ff_dz_scale_max)
          : 1.0f;

  out.mode = mode_;
  out.fault = RlFault::kNone;
  out.soft_start_alpha = alpha;
  out.hip_kp = params_.hip_kp * scale;
  out.hip_kd = params_.hip_kd * scale;

  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    const float q_des = (1.0f - alpha) * q_start_[i] + alpha * rl_q_des[i];
    const float ff = alpha * params_.hip_ff[i] * ff_dz_scale;
    out.q_hip_target[i] = q_des;
    out.tau_hip_ff[i] = Clamp(ff * scale, -params_.hw_hip_torque_limit, params_.hw_hip_torque_limit);

    const float tau_pd =
        ff + params_.hip_kp * (q_des - state.q_hip[i]) - params_.hip_kd * state.dq_hip[i];

    float env_cap = params_.model_hip_peak_torque;
    if (params_.model_hip_no_load_speed > 1e-3f) {
      if (params_.envelope_mode == RlEnvelopeMode::kDirectedCorner15) {
        const float dir_spd = std::max(0.0f, SignNonZero(tau_pd) * state.dq_hip[i]);
        const float factor =
            Clamp((1.0f - dir_spd / params_.model_hip_no_load_speed) / 0.15f, 0.0f, 1.0f);
        env_cap = params_.model_hip_peak_torque * factor;
      } else {
        const float factor =
            Clamp(1.0f - std::fabs(state.dq_hip[i]) / params_.model_hip_no_load_speed, 0.0f, 1.0f);
        env_cap = params_.model_hip_peak_torque * factor;
      }
    }
    const float max_tau = std::min(env_cap, params_.hw_hip_torque_limit);
    out.tau_hip[i] = Clamp(tau_pd, -max_tau, max_tau) * scale;
  }

  for (std::size_t j = 0; j < kRlNumWheels; ++j) {
    const float a_w = last_action_[kRlNumHips + j];
    float tau_w = 0.0f;
    if (params_.envelope_mode == RlEnvelopeMode::kDirectedCorner15) {
      float factor = 1.0f;
      if (params_.model_wheel_no_load_speed > 1e-3f) {
        const float fwd_spd = std::max(0.0f, SignNonZero(a_w) * state.dq_wheel[j]);
        factor =
            Clamp((1.0f - fwd_spd / params_.model_wheel_no_load_speed) / 0.15f, 0.0f, 1.0f);
      }
      tau_w = params_.model_wheel_peak_torque * factor * a_w;
    } else {
      const float cmd_tau = params_.model_wheel_cmd_scale * a_w;
      float factor = 1.0f;
      if (params_.model_wheel_no_load_speed > 1e-3f) {
        factor = Clamp(1.0f - std::fabs(state.dq_wheel[j]) / params_.model_wheel_no_load_speed,
                       0.0f, 1.0f);
      }
      const float cap = params_.model_wheel_peak_torque * factor;
      tau_w = Clamp(cmd_tau, -cap, cap);
    }
    tau_w = Clamp(tau_w, -params_.hw_wheel_torque_limit, params_.hw_wheel_torque_limit);
    out.tau_wheel[j] = tau_w * alpha * scale;
  }

  return out;
}

}  // namespace control
