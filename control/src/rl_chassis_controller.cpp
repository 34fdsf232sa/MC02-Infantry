#include "control/rl_chassis_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace control {
namespace {

float Sanitize(float x) { return std::isfinite(x) ? x : 0.0f; }

float Clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

float Unit(float x) { return Clamp(x, 0.0f, 1.0f); }

float SmoothStep(float u) {
  u = Unit(u);
  return u * u * (3.0f - 2.0f * u);
}

float SignNonZero(float x) {
  if (x > 0.0f) return 1.0f;
  if (x < 0.0f) return -1.0f;
  return 0.0f;
}

bool IsHeadlessMode(StandupMode mode) {
  return mode == StandupMode::kRlUnifiedHeadless || mode == StandupMode::kLqrHeadless;
}

bool IsLqrRoute(StandupMode mode) {
  return mode == StandupMode::kLqrHeadless || mode == StandupMode::kLqrToRlFull;
}

bool RunPolicyInference(RlInferFn infer_fn, void* infer_ctx, const float* obs,
                        std::size_t obs_dim, std::array<float, kRlActionDim>& action_out) {
  std::array<float, kRlActionDim> raw_action{};
  if (infer_fn == nullptr || !infer_fn(infer_ctx, obs, obs_dim, raw_action)) {
    return false;
  }
  for (std::size_t i = 0; i < kRlActionDim; ++i) {
    if (!std::isfinite(raw_action[i])) {
      return false;
    }
    action_out[i] = Clamp(raw_action[i], -1.0f, 1.0f);
  }
  return true;
}

}  // namespace

RlChassisParams PresetRlChassisParams(StandupMode mode) {
  RlChassisParams p{};
  p.standup_mode = mode;

  if (mode == StandupMode::kLegacyDirect) {
    p.model_kind = RlModelKind::kFullVehicle;
    p.envelope_mode = RlEnvelopeMode::kLinearSymmetric;
    p.nom_hips = {0.425f, -0.225f, 0.425f, -0.225f};
    p.actor_nom_hips = {0.42463930f, -0.22568461f, 0.42415699f, -0.22522276f};
    p.hip_ff = {2.4989f, -10.2442f, 2.4989f, -10.2442f};
    p.height_scaled_hip_ff = true;
    p.hip_kp = 80.0f;
    p.hip_kd = 2.6f;
    p.hip_span = 0.35f;
    p.max_cmd_vx = 1.25f;
    p.max_cmd_wz = 2.40f;
    p.min_cmd_dz = -0.06f;
    p.max_cmd_dz = 0.06f;
    p.start_min_up_z = 0.70f;
    p.hard_hip_angle_limit = 1.35f;
    p.hard_pair_diff_min = -1.55f;
    p.hard_pair_diff_max = 1.45f;
    return p;
  }

  p.envelope_mode = RlEnvelopeMode::kLinearSymmetric;
  p.nom_hips = {0.425f, -0.225f, 0.425f, -0.225f};
  p.height_scaled_hip_ff = true;
  p.hip_kp = 80.0f;
  p.hip_kd = 2.6f;
  p.hip_span = 0.35f;
  p.start_min_up_z = 0.8660254f;  // cos(30 deg)
  p.run_min_up_z = 0.50f;         // cos(60 deg)
  p.standup_timeout_s = 4.0f;
  p.hard_hip_angle_limit = 0.80f;
  p.hard_pair_diff_min = -1.16f;
  p.hard_pair_diff_max = 1.06f;

  if (IsHeadlessMode(mode)) {
    p.model_kind = RlModelKind::kChassisOnly;
    p.actor_nom_hips = {0.42644856f, -0.23181598f, 0.42646477f, -0.23071284f};
    p.hip_ff = {6.9073735f, -7.8605433f, 7.0624533f, -8.0571839f};
    p.max_cmd_vx = 0.7f;
    p.max_cmd_wz = 1.0f;
    p.min_cmd_dz = -0.05f;
    p.max_cmd_dz = 0.05f;
  } else {
    p.model_kind = RlModelKind::kFullVehicle;
    p.actor_nom_hips = {0.40992137f, -0.24506667f, 0.40993757f, -0.24396352f};
    p.hip_ff = {8.2129f, -9.0951f, 8.3367f, -9.2452f};
    p.max_cmd_vx = 0.8f;
    p.max_cmd_wz = 1.2f;
    p.min_cmd_dz = -0.05f;
    p.max_cmd_dz = 0.05f;
  }
  return p;
}

RlChassisParams PresetRlChassisParams(RlModelKind kind) {
  if (kind == RlModelKind::kFullVehicle) {
    return PresetRlChassisParams(StandupMode::kRlUnifiedFull);
  }
  if (kind == RlModelKind::kLegacy25D) {
    RlChassisParams p{};
    p.standup_mode = StandupMode::kLegacyDirect;
    p.model_kind = RlModelKind::kLegacy25D;
    p.envelope_mode = RlEnvelopeMode::kDirectedCorner15;
    p.nom_hips = {0.425f, -0.225f, 0.425f, -0.225f};
    p.actor_nom_hips = p.nom_hips;
    p.hip_ff = {5.2003270f, -5.7378668f, 5.1966265f, -5.7237352f};
    p.height_scaled_hip_ff = false;
    p.hip_kp = 45.0f;
    p.hip_kd = 1.4f;
    p.hip_span = 0.45f;
    p.max_cmd_vx = 2.0f;
    p.max_cmd_wz = 4.0f;
    p.min_cmd_dz = -0.05f;
    p.max_cmd_dz = 0.06f;
    p.start_min_up_z = 0.70f;
    p.hard_hip_angle_limit = 1.35f;
    p.hard_pair_diff_min = -1.55f;
    p.hard_pair_diff_max = 1.45f;
    return p;
  }
  return PresetRlChassisParams(StandupMode::kRlUnifiedHeadless);
}

std::size_t RlFrameDim(RlModelKind kind) {
  return kind == RlModelKind::kLegacy25D ? kRlChassisFrameDim : kRlFullFrameDim;
}

std::size_t RlObsDim(RlModelKind kind) {
  return kRlHistoryLen * RlFrameDim(kind);
}

const char* RlModelKindName(RlModelKind kind) {
  switch (kind) {
    case RlModelKind::kChassisOnly:
      return "v6_headless(145D,0N)";
    case RlModelKind::kFullVehicle:
      return "v6_full(145D,0N)";
    case RlModelKind::kLegacy25D:
      return "legacy(125D)";
  }
  return "UNKNOWN";
}

const char* StandupModeName(StandupMode mode) {
  switch (mode) {
    case StandupMode::kRlUnifiedHeadless:
      return "RL_UNIFIED_HEADLESS";
    case StandupMode::kLqrHeadless:
      return "LQR_HEADLESS";
    case StandupMode::kRlUnifiedFull:
      return "RL_UNIFIED";
    case StandupMode::kLqrToRlFull:
      return "LQR_TO_RL_WALK";
    case StandupMode::kLegacyDirect:
      return "LEGACY_DIRECT";
  }
  return "UNKNOWN";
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
    case RlFault::kStandupTimeout:
      return "STANDUP_TIMEOUT";
    case RlFault::kCanTxFailed:
      return "CanTxFailed";
    case RlFault::kStartSwing: return "START_SWING";
    case RlFault::kStartFold: return "START_FOLD";
    case RlFault::kStartAsymmetry: return "START_ASYMMETRY";
    case RlFault::kStartMotion: return "START_MOTION";
    case RlFault::kStartFeedback: return "START_FEEDBACK";
    case RlFault::kHipFrameRejected: return "HIP_FRAME_REJECTED";
    case RlFault::kControlGap: return "CONTROL_GAP";
    case RlFault::kEmergencyStop: return "EMERGENCY_STOP";
  }
  return "UNKNOWN";
}

RlChassisController::RlChassisController(const RlChassisParams& params) : params_(params) {
  params_.torque_scale = Clamp(Sanitize(params_.torque_scale), 0.0f, 1.0f);
  if (params_.policy_decimation == 0u) {
    params_.policy_decimation = 1u;
  }
  if (!(params_.control_dt > 0.0f)) {
    params_.control_dt = 0.002f;
  }
  Reset();
}

void RlChassisController::Reset() {
  stable_ticks_ = 0;
  mode_ = RlMode::kDisabled;
  fault_ = RlFault::kNone;
  history_initialized_ = false;
  decimation_counter_ = 0;
  soft_start_counter_ = 0;
  standup_ticks_ = 0;
  policy_steps_ = 0;
  q_start_ = params_.nom_hips;
  last_action_.fill(0.0f);
  obs_history_.fill(0.0f);

  LqrStandupParams lp{};
  lp.headless = (params_.model_kind == RlModelKind::kChassisOnly) ||
                IsHeadlessMode(params_.standup_mode);
  lp.ramp_s = static_cast<double>(params_.lqr_ramp_s > 0.0f ? params_.lqr_ramp_s : 1.15f);
  lp.nominal_dt = 0.005;
  lp.delay_s = static_cast<double>(Clamp(Sanitize(params_.lqr_delay_s), 0.0f, 0.020f));
  lqr_.Reset(lp);
  walk_history_.Reset(lp.headless);
  lqr_out_ = LqrStandupOutput{};
  in_blend_ = false;
  blend_elapsed_ = 0.0f;
}

void RlChassisController::ForceFault(RlFault fault) {
  const bool headless = (params_.model_kind == RlModelKind::kChassisOnly) ||
                        IsHeadlessMode(params_.standup_mode);
  mode_ = RlMode::kFault;
  fault_ = fault;
  stable_ticks_ = 0;
  history_initialized_ = false;
  decimation_counter_ = 0U;
  soft_start_counter_ = 0U;
  standup_ticks_ = 0U;
  last_action_.fill(0.0f);
  obs_history_.fill(0.0f);
  in_blend_ = false;
  blend_elapsed_ = 0.0f;
  lqr_.Reset();
  walk_history_.Reset(headless);
  lqr_out_ = LqrStandupOutput{};
}

void RlChassisController::SetParams(const RlChassisParams& params) {
  params_ = params;
  params_.torque_scale = Clamp(Sanitize(params_.torque_scale), 0.0f, 1.0f);
  if (params_.policy_decimation == 0u) {
    params_.policy_decimation = 1u;
  }
  if (!(params_.control_dt > 0.0f)) {
    params_.control_dt = 0.002f;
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

  // [9..12]: 四髋关节角相对策略均衡零点的偏差 q_hip - actor_nom_hips
  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    frame_out[9u + i] = Sanitize(state.q_hip[i]) - params_.actor_nom_hips[i];
  }

  // [13..16]: 四髋关节角速度 * 0.12
  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    frame_out[13u + i] = Sanitize(state.dq_hip[i]) * 0.12f;
  }

  // [17..18]: 双轮输出轴角速度 * 0.05
  frame_out[17] = Sanitize(state.dq_wheel[0]) * 0.05f;
  frame_out[18] = Sanitize(state.dq_wheel[1]) * 0.05f;

  std::size_t idx = 19u;
  if (params_.model_kind != RlModelKind::kLegacy25D) {
    const bool use_aux =
        (params_.model_kind == RlModelKind::kFullVehicle) && state.gimbal_online;
    const float gyaw = use_aux ? Sanitize(state.gimbal_yaw) : 0.0f;
    const float gpitch = use_aux ? Sanitize(state.gimbal_pitch) : 0.0f;
    const float gdyaw = use_aux ? Sanitize(state.gimbal_yaw_rate) : 0.0f;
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

RlFault RlChassisController::CheckSafety(const RlChassisState& state, bool strict_tilt) const {
  if (!state.imu_online) {
    return RlFault::kImuTimeout;
  }
  if (!state.hips_online) {
    return RlFault::kHipTimeout;
  }
  if (!state.wheels_online) {
    return RlFault::kWheelTimeout;
  }

  for (std::size_t i = 0; i < 3u; ++i) {
    if (!std::isfinite(state.gyro_body[i]) || !std::isfinite(state.up_in_body[i])) {
      return RlFault::kTiltExceeded;
    }
  }
  for (std::size_t j = 0; j < kRlNumWheels; ++j) {
    if (!std::isfinite(state.dq_wheel[j])) {
      return RlFault::kJointLimitExceeded;
    }
  }

  const float min_z = strict_tilt ? params_.start_min_up_z : params_.run_min_up_z;
  if (!(min_z > 0.0f && min_z <= 1.0f && state.up_in_body[2] >= min_z)) {
    return RlFault::kTiltExceeded;
  }
  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    if (!(std::fabs(state.q_hip[i]) < params_.hard_hip_angle_limit) ||
        !std::isfinite(state.dq_hip[i])) return RlFault::kJointLimitExceeded;
  }
  for (std::size_t i : {0u, 2u}) {
    const float diff = state.q_hip[i] - state.q_hip[i + 1];
    if (!(diff > params_.hard_pair_diff_min && diff < params_.hard_pair_diff_max)) {
      return RlFault::kJointLimitExceeded;
    }
  }
  return RlFault::kNone;
}

bool RlChassisController::Quiet(const RlChassisState& state) {
  for (float v : state.gyro_body) if (std::fabs(v) > StandupGuard::gyro_max) return false;
  for (float v : state.dq_hip) if (std::fabs(v) > StandupGuard::hip_speed_max) return false;
  for (float v : state.dq_wheel) if (std::fabs(v) > StandupGuard::wheel_speed_max) return false;
  return true;
}

namespace {
bool Standing(const RlChassisState& state, const RlChassisParams& p) {
  if (!RlChassisController::Quiet(state) || state.up_in_body[2] < StandupGuard::upright_z) return false;
  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    if (std::fabs(state.q_hip[i] - p.actor_nom_hips[i]) > StandupGuard::stand_error_max)
      return false;
  }
  return true;
}
}  // namespace

RlFault RlChassisController::ValidateStart(const RlChassisState& state) const {
  const auto hard = CheckSafety(state, true);
  if (hard != RlFault::kNone) return hard;
  const auto& q = state.q_hip;
  for (std::size_t i : {0u, 2u}) {
    const float front = q[i] - params_.nom_hips[i];
    const float rear = q[i + 1] - params_.nom_hips[i + 1];
    const float swing = (front + rear) * 0.5f;
    const float fold = (rear - front) * 0.5f;
    if (std::fabs(swing) > StandupGuard::swing_max) return RlFault::kStartSwing;
    // LQR has a continuous trajectory. Direct walking requires near-stand.
    if (fold < StandupGuard::fold_min || fold > StandupGuard::fold_max ||
        (fold > StandupGuard::nominal_max && !IsLqrRoute(params_.standup_mode) &&
         (params_.standup_mode == StandupMode::kLegacyDirect || fold < StandupGuard::crouch_min)))
      return RlFault::kStartFold;
  }
  if (std::fabs(q[0] - q[2]) > StandupGuard::asymmetry_max ||
      std::fabs(q[1] - q[3]) > StandupGuard::asymmetry_max) return RlFault::kStartAsymmetry;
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
  std::memmove(obs_history_.data(), obs_history_.data() + frame_dim,
               (kRlHistoryLen - 1u) * frame_dim * sizeof(float));
  std::memcpy(obs_history_.data() + (kRlHistoryLen - 1u) * frame_dim, frame.data(),
              frame_dim * sizeof(float));
}

std::array<float, kRlNumHips> RlChassisController::ComputeHipTargets(
    const std::array<float, kRlActionDim>& action,
    const std::array<float, kRlNumHips>& ref_hips) const {
  std::array<float, kRlNumHips> q_des{};
  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    const float raw = ref_hips[i] + params_.hip_span * Clamp(Sanitize(action[i]), -1.0f, 1.0f);
    q_des[i] = Clamp(raw, params_.hip_target_min, params_.hip_target_max);
  }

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
  if (!cmd.enabled) {
    Reset();
    RlChassisOutput out{};
    out.mode = RlMode::kDisabled;
    out.fault = RlFault::kNone;
    return out;
  }

  if (mode_ == RlMode::kFault) {
    RlChassisOutput out{};
    out.mode = mode_;
    out.fault = fault_;
    return out;
  }

  // 起身/软启动阶段执行较严格的倾角门限 (start_min_up_z)；进入 Active 后放宽至 run_min_up_z
  const bool strict_tilt = (mode_ == RlMode::kDisabled || mode_ == RlMode::kSoftStart);
  RlFault safety_fault = mode_ == RlMode::kDisabled ? ValidateStart(state)
                                                     : CheckSafety(state, strict_tilt);
  if (safety_fault == RlFault::kNone && mode_ != RlMode::kActive &&
      params_.model_kind != RlModelKind::kLegacy25D) {
    const float elapsed = static_cast<float>(standup_ticks_) * params_.control_dt;
    if (!(elapsed < params_.standup_timeout_s)) safety_fault = RlFault::kStandupTimeout;
    stable_ticks_ = Standing(state, params_) ? stable_ticks_ + 1U : 0U;
  }
  if (safety_fault != RlFault::kNone) {
    mode_ = RlMode::kFault;
    fault_ = safety_fault;
    RlChassisOutput out{};
    out.mode = mode_;
    out.fault = fault_;
    return out;
  }

  if (params_.standup_mode == StandupMode::kLegacyDirect) {
    if (mode_ != RlMode::kActive && params_.model_kind != RlModelKind::kLegacy25D)
      return StepLegacyDirect(state, {0, 0, 0, true}, infer_fn, infer_ctx);
    return StepLegacyDirect(state, cmd, infer_fn, infer_ctx);
  }
  if (IsLqrRoute(params_.standup_mode)) {
    return StepLqrToRl(state, cmd, infer_fn, infer_ctx);
  }
  return StepRlUnified(state, cmd, infer_fn, infer_ctx);
}

RlChassisOutput RlChassisController::StepLegacyDirect(const RlChassisState& state,
                                                      const RlChassisCommand& cmd,
                                                      RlInferFn infer_fn, void* infer_ctx) {
  RlChassisOutput out{};
  if (mode_ == RlMode::kDisabled) {
    q_start_ = state.q_hip;
    last_action_.fill(0.0f);
    history_initialized_ = false;
    decimation_counter_ = 0;
    soft_start_counter_ = 0;
    mode_ = (params_.soft_start_steps || params_.model_kind != RlModelKind::kLegacy25D)
                ? RlMode::kSoftStart : RlMode::kActive;
  }

  if (decimation_counter_ == 0u) {
    std::array<float, kRlFullFrameDim> frame{};
    const std::size_t fdim = BuildSingleFrame(state, cmd, last_action_, frame);
    if (!history_initialized_) {
      InitHistoryWithFrame(frame, fdim);
    } else {
      PushHistoryFrame(frame, fdim);
    }

    if (!RunPolicyInference(infer_fn, infer_ctx, obs_history_.data(), fdim * kRlHistoryLen,
                            last_action_)) {
      mode_ = RlMode::kFault;
      fault_ = RlFault::kInferenceFailed;
      out.mode = mode_;
      out.fault = fault_;
      return out;
    }
    ++policy_steps_;
    out.policy_updated = true;
  }
  decimation_counter_ = (decimation_counter_ + 1u) % params_.policy_decimation;

  float alpha = 1.0f;
  if (mode_ == RlMode::kSoftStart) {
    ++soft_start_counter_;
    ++standup_ticks_;
    if (soft_start_counter_ >= params_.soft_start_steps) {
      if (params_.model_kind == RlModelKind::kLegacy25D || StableSeconds() >= StandupGuard::dwell_s)
        mode_ = RlMode::kActive;
      alpha = 1.0f;
    } else {
      alpha = static_cast<float>(soft_start_counter_) /
              static_cast<float>(params_.soft_start_steps);
    }
  }

  const std::array<float, kRlNumHips> rl_q_des =
      ComputeHipTargets(last_action_, params_.actor_nom_hips);
  const float scale = Clamp(Sanitize(params_.torque_scale), 0.0f, 1.0f);
  const float dz_clamped = Clamp(Sanitize(cmd.dz), params_.min_cmd_dz, params_.max_cmd_dz);
  const float ff_scale =
      params_.height_scaled_hip_ff ? Clamp(1.0f - 2.4f * dz_clamped, 0.70f, 1.30f) : 1.0f;

  out.mode = mode_;
  out.fault = RlFault::kNone;
  out.soft_start_alpha = alpha;
  out.hip_kp = params_.hip_kp * scale;
  out.hip_kd = params_.hip_kd * scale;

  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    const float q_des = (1.0f - alpha) * q_start_[i] + alpha * rl_q_des[i];
    const float ff = alpha * params_.hip_ff[i] * ff_scale;
    out.q_hip_target[i] = q_des;
    out.tau_hip_ff[i] =
        Clamp(ff * scale, -params_.hw_hip_torque_limit, params_.hw_hip_torque_limit);

    const float tau_pd =
        ff + params_.hip_kp * (q_des - state.q_hip[i]) - params_.hip_kd * state.dq_hip[i];

    out.terms.pd[i] = tau_pd - ff;
    out.terms.bias[i] = ff;
    out.terms.before_limit[i] = tau_pd;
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
    out.terms.before_limit[4 + j] = a_w * (params_.envelope_mode == RlEnvelopeMode::kDirectedCorner15
        ? params_.model_wheel_peak_torque : params_.model_wheel_cmd_scale);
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

RlChassisOutput RlChassisController::StepRlUnified(const RlChassisState& state,
                                                   const RlChassisCommand& cmd,
                                                   RlInferFn infer_fn, void* infer_ctx) {
  RlChassisOutput out{};
  if (mode_ == RlMode::kDisabled) {
    q_start_ = state.q_hip;
    last_action_.fill(0.0f);
    history_initialized_ = false;
    decimation_counter_ = 0;
    standup_ticks_ = 0;
    policy_steps_ = 0;
    mode_ = RlMode::kSoftStart;
  }

  const float t = static_cast<float>(standup_ticks_) * params_.control_dt;
  RlChassisCommand eff_cmd = cmd;
  if (mode_ == RlMode::kSoftStart && t >= params_.crouch_grace_s &&
      decimation_counter_ == 0u && StableSeconds() >= StandupGuard::dwell_s) {
    mode_ = RlMode::kActive;
  }
  if (mode_ != RlMode::kActive || t < params_.crouch_hold_cmd_s) {
    eff_cmd.vx = 0.0f;
    eff_cmd.wz = 0.0f;
    eff_cmd.dz = 0.0f;
  }

  // 50 Hz 策略推理（第 0 拍重复首帧填满 5 帧历史，保持与训练对齐）
  if (decimation_counter_ == 0u) {
    std::array<float, kRlFullFrameDim> frame{};
    const std::size_t fdim = BuildSingleFrame(state, eff_cmd, last_action_, frame);
    if (!history_initialized_) {
      InitHistoryWithFrame(frame, fdim);
    } else {
      PushHistoryFrame(frame, fdim);
    }

    if (!RunPolicyInference(infer_fn, infer_ctx, obs_history_.data(), fdim * kRlHistoryLen,
                            last_action_)) {
      mode_ = RlMode::kFault;
      fault_ = RlFault::kInferenceFailed;
      out.mode = mode_;
      out.fault = fault_;
      return out;
    }
    ++policy_steps_;
    out.policy_updated = true;
  }
  decimation_counter_ = (decimation_counter_ + 1u) % params_.policy_decimation;

  // Route 1 收腿自主起身光滑轨迹（REMOTE_DS5_INTEGRATION.md actorTorque）
  const float u = (params_.crouch_ramp_s > 0.0f) ? Unit(t / params_.crouch_ramp_s) : 1.0f;
  const float s = SmoothStep(u);
  const float fade = (params_.wheel_assist_fade_s > 0.0f)
                         ? Unit((params_.crouch_grace_s - t) / params_.wheel_assist_fade_s)
                         : 0.0f;

  std::array<float, kRlNumHips> ref{};
  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    ref[i] = (1.0f - s) * q_start_[i] + s * params_.actor_nom_hips[i];
  }
  const std::array<float, kRlNumHips> target = ComputeHipTargets(last_action_, ref);

  const float dh = Clamp(Sanitize(eff_cmd.dz), params_.min_cmd_dz, params_.max_cmd_dz);
  const float dh_scale = Clamp(1.0f - 2.4f * dh, 0.70f, 1.30f);
  const float scale = Clamp(Sanitize(params_.torque_scale), 0.0f, 1.0f);

  const float kd = params_.hip_kd * (0.24f + 0.76f * s * s * s);
  const float lift = 5.0f + 14.0f * Unit(u / 0.18f);
  const float release_blend = Unit(10.0f * s - 9.0f);

  out.mode = mode_;
  out.fault = RlFault::kNone;
  out.soft_start_alpha = s;
  out.hip_kp = params_.hip_kp * scale;
  out.hip_kd = kd * scale;

  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    float cap = params_.model_hip_peak_torque *
                Unit(1.0f - std::fabs(Sanitize(state.dq_hip[i])) / params_.model_hip_no_load_speed);
    cap -= (1.0f - release_blend) * std::max(0.0f, cap - lift);
    const float max_tau = std::min(cap, params_.hw_hip_torque_limit);
    const float bias = params_.hip_ff[i] * dh_scale * (0.35f + 0.65f * s);
    const float tau_pd =
        bias + params_.hip_kp * (target[i] - state.q_hip[i]) - kd * state.dq_hip[i];

    out.terms.pd[i] = tau_pd - bias;
    out.terms.bias[i] = bias;
    out.terms.before_limit[i] = tau_pd;
    out.q_hip_target[i] = target[i];
    out.tau_hip_ff[i] = Clamp(bias * scale, -max_tau, max_tau);
    out.tau_hip[i] = Clamp(tau_pd, -max_tau, max_tau) * scale;
  }

  const float assist =
      params_.wheel_assist_kp *
          (-Sanitize(state.up_in_body[0]) - params_.wheel_assist_pitch_bias * (1.0f - s)) +
      params_.wheel_assist_kd * Sanitize(state.gyro_body[1]) +
      params_.wheel_assist_dw_gain *
          (Sanitize(state.dq_wheel[0]) + Sanitize(state.dq_wheel[1]));

  for (std::size_t j = 0; j < kRlNumWheels; ++j) {
    const float env_cap =
        params_.model_wheel_peak_torque *
        Unit(1.0f - std::fabs(Sanitize(state.dq_wheel[j])) / params_.model_wheel_no_load_speed);
    const float max_w = std::min(env_cap, params_.hw_wheel_torque_limit);
    const float raw_w =
        params_.model_wheel_cmd_scale * last_action_[kRlNumHips + j] + fade * assist;
    out.terms.wheel_assist = fade * assist;
    out.terms.before_limit[4 + j] = raw_w;
    out.tau_wheel[j] = Clamp(raw_w, -max_w, max_w) * scale;
  }

  ++standup_ticks_;
  return out;
}

RlChassisOutput RlChassisController::StepLqrToRl(const RlChassisState& state,
                                                 const RlChassisCommand& cmd,
                                                 RlInferFn infer_fn, void* infer_ctx) {
  RlChassisOutput out{};
  const bool headless = (params_.model_kind == RlModelKind::kChassisOnly) ||
                        IsHeadlessMode(params_.standup_mode);

  if (mode_ == RlMode::kDisabled) {
    q_start_ = state.q_hip;
    last_action_.fill(0.0f);
    history_initialized_ = false;
    decimation_counter_ = 0;
    standup_ticks_ = 0;
    policy_steps_ = 0;
    in_blend_ = false;
    blend_elapsed_ = 0.0f;

    LqrStandupParams lp{};
    lp.headless = headless;
    lp.ramp_s = static_cast<double>(params_.lqr_ramp_s > 0.0f ? params_.lqr_ramp_s : 1.15f);
    lp.nominal_dt = 0.005;
    lp.delay_s = static_cast<double>(Clamp(Sanitize(params_.lqr_delay_s), 0.0f, 0.020f));
    lqr_.Reset(lp);
    walk_history_.Reset(headless);
    lqr_out_ = LqrStandupOutput{};
    mode_ = RlMode::kSoftStart;
  }

  // 一旦完成 0.20s 混合并进入 kActive，按标准 50 Hz RL 行走执行
  if (mode_ == RlMode::kActive) {
    if (decimation_counter_ == 0u) {
      std::array<float, kRlFullFrameDim> frame{};
      const std::size_t fdim = BuildSingleFrame(state, cmd, last_action_, frame);
      if (!history_initialized_) {
        InitHistoryWithFrame(frame, fdim);
      } else {
        PushHistoryFrame(frame, fdim);
      }
      if (!RunPolicyInference(infer_fn, infer_ctx, obs_history_.data(), fdim * kRlHistoryLen,
                              last_action_)) {
        mode_ = RlMode::kFault;
        fault_ = RlFault::kInferenceFailed;
        out.mode = mode_;
        out.fault = fault_;
        return out;
      }
      ++policy_steps_;
      out.policy_updated = true;
    }
    decimation_counter_ = (decimation_counter_ + 1u) % params_.policy_decimation;

    const std::array<float, kRlNumHips> target =
        ComputeHipTargets(last_action_, params_.actor_nom_hips);
    const float dh = Clamp(Sanitize(cmd.dz), params_.min_cmd_dz, params_.max_cmd_dz);
    const float dh_scale = Clamp(1.0f - 2.4f * dh, 0.70f, 1.30f);
    const float scale = Clamp(Sanitize(params_.torque_scale), 0.0f, 1.0f);

    out.mode = RlMode::kActive;
    out.fault = RlFault::kNone;
    out.soft_start_alpha = 1.0f;
    out.hip_kp = params_.hip_kp * scale;
    out.hip_kd = params_.hip_kd * scale;

    for (std::size_t i = 0; i < kRlNumHips; ++i) {
      const float env_cap =
          params_.model_hip_peak_torque *
          Unit(1.0f - std::fabs(Sanitize(state.dq_hip[i])) / params_.model_hip_no_load_speed);
      const float max_tau = std::min(env_cap, params_.hw_hip_torque_limit);
      const float bias = params_.hip_ff[i] * dh_scale;
      const float tau_pd =
          bias + params_.hip_kp * (target[i] - state.q_hip[i]) - params_.hip_kd * state.dq_hip[i];
      out.terms.pd[i] = tau_pd - bias;
      out.terms.bias[i] = bias;
      out.terms.before_limit[i] = tau_pd;
      out.q_hip_target[i] = target[i];
      out.tau_hip_ff[i] = Clamp(bias * scale, -max_tau, max_tau);
      out.tau_hip[i] = Clamp(tau_pd, -max_tau, max_tau) * scale;
    }

    for (std::size_t j = 0; j < kRlNumWheels; ++j) {
      const float env_cap =
          params_.model_wheel_peak_torque *
          Unit(1.0f - std::fabs(Sanitize(state.dq_wheel[j])) / params_.model_wheel_no_load_speed);
      const float max_w = std::min(env_cap, params_.hw_wheel_torque_limit);
      out.terms.before_limit[4 + j] = params_.model_wheel_cmd_scale * last_action_[kRlNumHips + j];
      out.tau_wheel[j] =
          Clamp(params_.model_wheel_cmd_scale * last_action_[kRlNumHips + j], -max_w, max_w) *
          scale;
    }
    return out;
  }

  // Route 2 起身（200 Hz LQR: 500 Hz 下在 mod10 == {0,3,5,8} 处执行，步长 4ms/6ms 交替）
  const std::uint32_t mod10 = standup_ticks_ % 10u;
  double lqr_dt = 0.0;
  if (mod10 == 0u || mod10 == 5u) {
    lqr_dt = 0.004;
  } else if (mod10 == 3u || mod10 == 8u) {
    lqr_dt = 0.006;
  }

  const std::array<double, 3> up_d{state.up_in_body[0], state.up_in_body[1], state.up_in_body[2]};
  const std::array<double, 3> gyro_d{state.gyro_body[0], state.gyro_body[1], state.gyro_body[2]};
  const std::array<double, 4> q_d{state.q_hip[0], state.q_hip[1], state.q_hip[2], state.q_hip[3]};
  const std::array<double, 4> dq_d{
      state.dq_hip[0], state.dq_hip[1], state.dq_hip[2], state.dq_hip[3]};
  const std::array<double, 2> dw_d{state.dq_wheel[0], state.dq_wheel[1]};

  if (lqr_dt > 0.0) {
    lqr_out_ = lqr_.Step(up_d, gyro_d, q_d, dq_d, dw_d, lqr_dt);
    if (!lqr_out_.valid) {
      mode_ = RlMode::kFault;
      fault_ = RlFault::kInferenceFailed;
      out.mode = mode_;
      out.fault = fault_;
      return out;
    }
  }

  const float standup_elapsed_s = static_cast<float>(standup_ticks_) * params_.control_dt;

  // 每 20 ms（50 Hz，mod10 == 0）推送观测历史；就绪后运行 ONNX/W8A16 并开启 0.20s 平滑交接
  if (mod10 == 0u) {
    const bool hist_full = walk_history_.Push(
        up_d, gyro_d, q_d, dq_d, dw_d,
        headless ? 0.0 : static_cast<double>(state.gimbal_yaw),
        headless ? 0.0 : static_cast<double>(state.gimbal_pitch),
        headless ? 0.0 : static_cast<double>(state.gimbal_yaw_rate),
        0.0, 0.0, 0.0);

    if ((!in_blend_ && lqr_out_.ready_for_rl_walk && hist_full) || in_blend_) {
      if (!RunPolicyInference(infer_fn, infer_ctx, walk_history_.Obs().data(), kLqrObsDim,
                              last_action_)) {
        mode_ = RlMode::kFault;
        fault_ = RlFault::kInferenceFailed;
        out.mode = mode_;
        out.fault = fault_;
        return out;
      }
      if (!in_blend_) {
        in_blend_ = true;
        blend_elapsed_ = 0.0f;
      }
      ++policy_steps_;
      out.policy_updated = true;
    }
  }

  std::array<double, kRlActionDim> cmd_tau = lqr_out_.tau_chassis;
  if (in_blend_) {
    std::array<double, kRlActionDim> a_d{};
    for (std::size_t i = 0; i < kRlActionDim; ++i) {
      a_d[i] = static_cast<double>(last_action_[i]);
    }
    const auto walk_tau = ComputeLqrActorTorque(a_d, q_d, dq_d, dw_d, 0.0, headless);
    cmd_tau = BlendStandAndWalk(
        lqr_out_.tau_chassis, walk_tau, static_cast<double>(blend_elapsed_), dq_d, dw_d,
        static_cast<double>(params_.lqr_blend_s));
  }

  const float scale = Clamp(Sanitize(params_.torque_scale), 0.0f, 1.0f);
  out.mode = RlMode::kSoftStart;
  out.fault = RlFault::kNone;
  out.force_pure_torque = true;
  out.lqr_ready_for_walk = lqr_out_.ready_for_rl_walk;
  out.lqr_blending = in_blend_;
  out.soft_start_alpha = in_blend_
                             ? SmoothStep(blend_elapsed_ /
                                          (params_.lqr_blend_s > 0.0f ? params_.lqr_blend_s : 0.20f))
                             : Unit(standup_elapsed_s /
                                    (params_.lqr_ramp_s > 0.0f ? params_.lqr_ramp_s : 1.15f));
  for (std::size_t i = 0; i < kRlActionDim; ++i)
    out.terms.before_limit[i] = static_cast<float>(cmd_tau[i]);
  std::array<double, kRlActionDim> applied_tau{};
  for (std::size_t i = 0; i < kRlNumHips; ++i) {
    out.q_hip_target[i] = static_cast<float>(lqr_out_.q_ref_hip[i]);
    out.tau_hip_ff[i] = 0.0f;
    out.tau_hip[i] = Clamp(static_cast<float>(cmd_tau[i]), -params_.hw_hip_torque_limit,
                           params_.hw_hip_torque_limit) *
                     scale;
    applied_tau[i] = static_cast<double>(out.tau_hip[i]);
  }
  for (std::size_t j = 0; j < kRlNumWheels; ++j) {
    out.tau_wheel[j] = Clamp(static_cast<float>(cmd_tau[kRlNumHips + j]),
                             -params_.hw_wheel_torque_limit, params_.hw_wheel_torque_limit) *
                       scale;
    applied_tau[kRlNumHips + j] = static_cast<double>(out.tau_wheel[j]);
  }

  if (lqr_dt > 0.0) {
    lqr_.OverrideLastPendingTorque(applied_tau);
  }
  if (mod10 == 0u) {
    // 起身与 0.20s 交接期内均以实际限幅+缩放后的施加力矩反推历史动作
    walk_history_.RecordApplied(applied_tau, q_d, dq_d);
  }

  ++standup_ticks_;
  if (in_blend_) {
    blend_elapsed_ += params_.control_dt;
    if (blend_elapsed_ >= params_.lqr_blend_s && lqr_out_.ready_for_rl_walk &&
        StableSeconds() >= StandupGuard::dwell_s) {
      in_blend_ = false;
      mode_ = RlMode::kActive;
      std::memcpy(obs_history_.data(), walk_history_.Obs().data(),
                  kLqrObsDim * sizeof(float));
      for (std::size_t i = 0; i < kRlActionDim; ++i) {
        last_action_[i] = static_cast<float>(walk_history_.LastAction()[i]);
      }
      history_initialized_ = true;
      decimation_counter_ = standup_ticks_ % params_.policy_decimation;
    }
  }
  return out;
}

}  // namespace control
