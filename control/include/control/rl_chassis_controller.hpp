#pragma once

// 轮腿步兵底盘强化学习平衡控制器（对齐 34fdsf232sa/MC02-Infantry-RL v6.3）。
// 纯算法与安全状态机，无 HAL / RTOS / Cube.AI 头文件依赖，可在主机上单测。
//
// 关节与执行器顺序（所有旋转轴均为机体系 +Y）：
//   髋关节 [0..3]: [left_front (LF), left_rear (LR), right_front (RF), right_rear (RR)]
//   驱动轮 [0..1]: [left_wheel (L), right_wheel (R)]
//   网络动作 a[0..5] ∈ [-1, 1]: a[0..3] 为四髋目标角残差，a[4..5] 为双轮力矩指令
//
// 控制频率结构：
//   内环执行频率 500 Hz (dt = 2 ms)，策略网络推理频率 50 Hz (每 10 个内环周期更新一次动作)，
//   Route 2 起身 LQR+VMC 以 200 Hz（500 Hz 下 6 ms / 4 ms 交替分拍）运行并经 0.20 s 平滑切入 RL。

#include <array>
#include <cstddef>
#include <cstdint>

#include "control/lqr_standup_controller.hpp"

namespace control {

inline constexpr std::size_t kRlNumHips = 4;
inline constexpr std::size_t kRlNumWheels = 2;
inline constexpr std::size_t kRlActionDim = 6;
inline constexpr std::size_t kRlHistoryLen = 5;
inline constexpr std::size_t kRlChassisFrameDim = 25;
inline constexpr std::size_t kRlFullFrameDim = 29;
inline constexpr std::size_t kRlChassisObsDim = kRlHistoryLen * kRlChassisFrameDim;  // 125
inline constexpr std::size_t kRlFullObsDim = kRlHistoryLen * kRlFullFrameDim;        // 145
inline constexpr std::size_t kRlMaxObsDim = kRlFullObsDim;

enum HipIndex : std::size_t {
  kHipLeftFront = 0,
  kHipLeftRear = 1,
  kHipRightFront = 2,
  kHipRightRear = 3,
};

enum WheelIndex : std::size_t {
  kWheelLeft = 0,
  kWheelRight = 1,
};

enum class RlModelKind : std::uint8_t {
  kChassisOnly = 0,  // v6.3 无头纯底盘 145D (辅助通道 [19..22] 固定 [0, 1, 0, 0])
  kFullVehicle = 1,  // v6.3 整车 145D (辅助通道 [19..22] 接入或无头部时归零)
  kLegacy25D = 2,    // 旧版 125D (5 x 25D) 兼容测试格式
};

enum class StandupMode : std::uint8_t {
  kRlUnifiedHeadless = 0,  // Route 1: stand_flat_0N_v6_headless + crouch wrapper
  kLqrHeadless = 1,        // Route 2: LQRStandupController(headless) -> 0.20s blend -> v6_headless
  kRlUnifiedFull = 2,      // Route 1: stand_flat_0N_v6 + crouch wrapper
  kLqrToRlFull = 3,        // Route 2: LQRStandupController(full) -> 0.20s blend -> v6_full
  kLegacyDirect = 4,       // 旧版直接线性软启动
};

enum class RlEnvelopeMode : std::uint8_t {
  kDirectedCorner15 = 0,  // 旧版 125D: 同向速度拐点 85% 空载转速线性降额
  kLinearSymmetric = 1,   // v4/v6 无气弹簧: 按 |dq| 线性降额
};

enum class RlMode : std::uint8_t {
  kDisabled = 0,   // 未使能（零力矩安全态）
  kSoftStart = 1,  // 起身/软启动/交接混合阶段
  kActive = 2,     // 正常闭环平衡阶段
  kFault = 3,      // 故障锁存（零力矩安全态，需松开使能后才允许重新解锁）
};

enum class RlFault : std::uint8_t {
  kNone = 0,
  kImuTimeout = 1,
  kHipTimeout = 2,
  kWheelTimeout = 3,
  kTiltExceeded = 4,
  kJointLimitExceeded = 5,
  kInferenceFailed = 6,
  kStandupTimeout = 7,
  kCanTxFailed = 8,
  kStartSwing = 9,
  kStartFold = 10,
  kStartAsymmetry = 11,
  kStartMotion = 12,
  kStartFeedback = 13,
  kHipFrameRejected = 14,
  kControlGap = 15,
  kEmergencyStop = 16,
};

// 神经网络前向推理回调：输入长度为 obs_dim (145 或 125) 的连续观测，输出 6 维动作。
using RlInferFn = bool (*)(void* ctx, const float* obs, std::size_t obs_dim,
                           std::array<float, kRlActionDim>& action_out);

struct RlChassisParams {
  StandupMode standup_mode = StandupMode::kRlUnifiedHeadless;
  RlModelKind model_kind = RlModelKind::kChassisOnly;
  RlEnvelopeMode envelope_mode = RlEnvelopeMode::kLinearSymmetric;

  // 控制节拍：500 Hz 内环 / 10 分频 = 50 Hz 策略推理
  float control_dt = 0.002f;
  std::uint32_t policy_decimation = 10;
  std::uint32_t soft_start_steps = 250;  // 仅 kLegacyDirect 使用

  // 标定/LQR XML 名义站姿 [LF, LR, RF, RR] (rad) 与 RL 策略平衡零点 / 重力前馈
  std::array<float, kRlNumHips> nom_hips{0.425f, -0.225f, 0.425f, -0.225f};
  std::array<float, kRlNumHips> actor_nom_hips{
      0.42644856f, -0.23181598f, 0.42646477f, -0.23071284f};
  std::array<float, kRlNumHips> hip_ff{
      6.9073735f, -7.8605433f, 7.0624533f, -8.0571839f};
  bool height_scaled_hip_ff = true;

  // 关节空间阻抗与位置映射参数
  float hip_kp = 80.0f;
  float hip_kd = 2.6f;
  float hip_span = 0.35f;
  float hip_target_min = -0.80f;
  float hip_target_max = 0.80f;
  float pair_diff_min = -1.20f;
  float pair_diff_max = 1.10f;

  // 电机速度-力矩外特性包络参数（与训练环境严格一致）
  float model_hip_peak_torque = 24.96f;
  float model_hip_no_load_speed = 23.0383f;
  float model_wheel_peak_torque = 4.1633f;
  float model_wheel_cmd_scale = 4.2f;
  float model_wheel_no_load_speed = 61.35f;

  // 实车硬件物理上限（小米一代 MIT 力矩帧量程 ±18 N·m，M3508+15.8:1 ±4.1633 N·m）
  float hw_hip_torque_limit = 18.0f;
  float hw_wheel_torque_limit = 4.1633f;
  float torque_scale = 1.0f;  // 调试安全总增益 [0, 1]

  // Route 1 收腿自主起身参数（v6/v6_headless）
  float crouch_ramp_s = 0.90f;
  float crouch_hold_cmd_s = 1.20f;
  float crouch_grace_s = 1.40f;
  float wheel_assist_fade_s = 0.20f;
  float wheel_assist_kp = 18.0f;
  float wheel_assist_kd = 0.55f;
  float wheel_assist_dw_gain = 0.03f;
  float wheel_assist_pitch_bias = 0.06f;

  // Route 2 LQR+VMC 起身与交接参数
  float lqr_ramp_s = 1.15f;
  float lqr_delay_s = 0.0f;
  float lqr_blend_s = 0.20f;
  float standup_timeout_s = 4.0f;

  // 观测限幅与指令限幅
  float obs_clip = 20.0f;
  float max_cmd_vx = 0.7f;    // m/s
  float max_cmd_wz = 1.0f;    // rad/s
  float min_cmd_dz = -0.05f;  // m
  float max_cmd_dz = 0.05f;   // m

  // 安全保护阈值（v6.3 实测髋角内护栏：单轴 |q|<0.80 rad，同侧前后差 (-1.16, +1.06) rad）
  float start_min_up_z = 0.8660254f;  // 起身与启动最小 cos(tilt) (30°)
  float run_min_up_z = 0.50f;         // 正常行走倾倒切断阈值 cos(tilt) (60°)
  float hard_hip_angle_limit = 0.80f;
  float hard_pair_diff_min = -1.16f;
  float hard_pair_diff_max = 1.06f;
};

// Commissioning windows in model coordinates. These do not replace mechanical limits.
struct StandupGuard {
  static constexpr float swing_max = 0.12f, asymmetry_max = 0.08f;
  static constexpr float fold_min = -0.08f, fold_max = 0.86f;
  static constexpr float nominal_max = 0.10f, crouch_min = 0.45f;
  static constexpr float upright_z = 0.9961947f;  // cos(5 deg)
  static constexpr float gyro_max = 0.40f, hip_speed_max = 0.50f;
  static constexpr float wheel_speed_max = 3.0f, stand_error_max = 0.08f;
  static constexpr float dwell_s = 0.30f;
};

struct RlChassisState {
  std::array<float, 3> gyro_body{0.0f, 0.0f, 0.0f};     // 机体系角速度 (rad/s)
  std::array<float, 3> up_in_body{0.0f, 0.0f, 1.0f};    // 世界 +Z 在机体系投影，直立为 [0,0,+1]
  std::array<float, kRlNumHips> q_hip{0.0f, 0.0f, 0.0f, 0.0f};    // 髋关节角 (rad)
  std::array<float, kRlNumHips> dq_hip{0.0f, 0.0f, 0.0f, 0.0f};   // 髋关节角速度 (rad/s)
  std::array<float, kRlNumWheels> dq_wheel{0.0f, 0.0f};           // 轮输出轴角速度 (rad/s)

  // 辅助轴相对状态（仅 kFullVehicle 模型使用；kChassisOnly 无头模型固定写入 [0, 1, 0, 0]）
  float gimbal_yaw = 0.0f;       // rad
  float gimbal_pitch = 0.0f;     // rad
  float gimbal_yaw_rate = 0.0f;  // rad/s
  bool gimbal_online = false;

  // 外部输入在线标志（任一关键传感器离线立即触发故障零力矩保护）
  bool imu_online = false;
  bool hips_online = false;
  bool wheels_online = false;
};

struct RlChassisCommand {
  float vx = 0.0f;       // 期望前进线速度 (m/s)
  float wz = 0.0f;       // 期望绕 +Z 偏航角速度 (rad/s)
  float dz = 0.0f;       // 期望高度偏移 (m)
  bool enabled = false;  // 使能死区开关（如 DS5 L1 按住或台架测试使能）
};

struct ControlTerms {
  std::array<float, 4> pd{}, bias{};
  std::array<float, 6> before_limit{};
  float wheel_assist{};
};

struct RlChassisOutput {
  ControlTerms terms{};
  RlMode mode = RlMode::kDisabled;
  RlFault fault = RlFault::kNone;
  bool policy_updated = false;     // 本拍是否执行了 50 Hz 神经网络推理
  bool force_pure_torque = false;  // Route 2 LQR 起身与 0.20s 混合期强制纯力矩发送（防双重 PD）
  bool lqr_ready_for_walk = false;
  bool lqr_blending = false;
  float soft_start_alpha = 0.0f;   // [0, 1]

  // 关节空间期望角度/增益/前馈（供 MIT 阻抗模式直接在电机 20kHz FOC 内执行）
  std::array<float, kRlNumHips> q_hip_target{0.0f, 0.0f, 0.0f, 0.0f};
  std::array<float, kRlNumHips> tau_hip_ff{0.0f, 0.0f, 0.0f, 0.0f};
  float hip_kp = 0.0f;
  float hip_kd = 0.0f;

  // 经速度-力矩包络与硬件限幅后的等效闭环力矩（供 MIT 纯力矩模式或监控使用）
  std::array<float, kRlNumHips> tau_hip{0.0f, 0.0f, 0.0f, 0.0f};
  std::array<float, kRlNumWheels> tau_wheel{0.0f, 0.0f};
};

// 返回与 MC02-Infantry-RL 训练/部署脚本严格一致的预设参数
RlChassisParams PresetRlChassisParams(StandupMode mode);
RlChassisParams PresetRlChassisParams(RlModelKind kind);

std::size_t RlFrameDim(RlModelKind kind);
std::size_t RlObsDim(RlModelKind kind);
const char* RlModelKindName(RlModelKind kind);
const char* StandupModeName(StandupMode mode);
const char* RlModeName(RlMode mode);
const char* RlFaultName(RlFault fault);

class RlChassisController {
 public:
  explicit RlChassisController(
      const RlChassisParams& params = PresetRlChassisParams(StandupMode::kRlUnifiedHeadless));

  void Reset();
  void ForceFault(RlFault fault);

  // 仅允许在未使能/故障停机态切换参数或模式；若在运行态调用会先强制切回 Disabled。
  void SetParams(const RlChassisParams& params);
  RlChassisParams& MutableParams() { return params_; }
  const RlChassisParams& Params() const { return params_; }

  void SetTorqueScale(float scale);
  float TorqueScale() const { return params_.torque_scale; }

  // 500 Hz 主步进函数与共用前置安全检查（使能前与预热期全程调用）
  RlFault ValidateState(const RlChassisState& state, bool strict_tilt) const {
    return CheckSafety(state, strict_tilt);
  }
  RlFault ValidateStart(const RlChassisState& state) const;
  static bool Quiet(const RlChassisState& state);
  float StableSeconds() const { return static_cast<float>(stable_ticks_) * params_.control_dt; }
  RlChassisOutput Step(const RlChassisState& state, const RlChassisCommand& cmd,
                       RlInferFn infer_fn, void* infer_ctx);

  // 构造单帧观测（用于诊断命令或单测直接核对 29D / 25D 向量）
  std::size_t BuildSingleFrame(const RlChassisState& state, const RlChassisCommand& cmd,
                               const std::array<float, kRlActionDim>& last_action,
                               std::array<float, kRlFullFrameDim>& frame_out) const;

  RlMode Mode() const { return mode_; }
  RlFault Fault() const { return fault_; }
  std::size_t ObsDim() const { return RlObsDim(params_.model_kind); }
  std::size_t FrameDim() const { return RlFrameDim(params_.model_kind); }
  const float* ObsData() const { return obs_history_.data(); }
  const std::array<float, kRlActionDim>& LastAction() const { return last_action_; }
  std::uint32_t PolicyStepCount() const { return policy_steps_; }
  bool IsInBlend() const { return in_blend_; }
  float StandupElapsedS() const { return static_cast<float>(standup_ticks_) * params_.control_dt; }

 private:
  RlFault CheckSafety(const RlChassisState& state, bool strict_tilt) const;
  void InitHistoryWithFrame(const std::array<float, kRlFullFrameDim>& frame,
                            std::size_t frame_dim);
  void PushHistoryFrame(const std::array<float, kRlFullFrameDim>& frame,
                        std::size_t frame_dim);
  std::array<float, kRlNumHips> ComputeHipTargets(
      const std::array<float, kRlActionDim>& action,
      const std::array<float, kRlNumHips>& ref_hips) const;
  RlChassisOutput StepLegacyDirect(const RlChassisState& state, const RlChassisCommand& cmd,
                                   RlInferFn infer_fn, void* infer_ctx);
  RlChassisOutput StepRlUnified(const RlChassisState& state, const RlChassisCommand& cmd,
                                RlInferFn infer_fn, void* infer_ctx);
  RlChassisOutput StepLqrToRl(const RlChassisState& state, const RlChassisCommand& cmd,
                              RlInferFn infer_fn, void* infer_ctx);

  RlChassisParams params_{};
  RlMode mode_ = RlMode::kDisabled;
  RlFault fault_ = RlFault::kNone;
  bool history_initialized_ = false;
  std::uint32_t decimation_counter_ = 0;
  std::uint32_t soft_start_counter_ = 0;
  std::uint32_t standup_ticks_ = 0;
  std::uint32_t stable_ticks_ = 0;
  std::uint32_t policy_steps_ = 0;
  std::array<float, kRlNumHips> q_start_{0.0f, 0.0f, 0.0f, 0.0f};
  std::array<float, kRlActionDim> last_action_{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  std::array<float, kRlMaxObsDim> obs_history_{};

  LQRStandupController lqr_{};
  WalkHistoryBuffer walk_history_{};
  LqrStandupOutput lqr_out_{};
  bool in_blend_ = false;
  float blend_elapsed_ = 0.0f;
};

}  // namespace control
