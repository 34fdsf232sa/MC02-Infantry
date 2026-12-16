#pragma once

// 轮腿步兵底盘第一版强化学习平衡控制器（严格对齐 34fdsf232sa/MC02-Infantry-RL）。
// 纯算法与安全状态机，无 HAL / RTOS / Cube.AI 头文件依赖，可在主机上单测。
//
// 关节与执行器顺序（所有旋转轴均为机体系 +Y）：
//   髋关节 [0..3]: [left_front (LF), left_rear (LR), right_front (RF), right_rear (RR)]
//   驱动轮 [0..1]: [left_wheel (L), right_wheel (R)]
//   网络动作 a[0..5] ∈ [-1, 1]: a[0..3] 为四髋目标角残差，a[4..5] 为双轮力矩指令
//
// 控制频率结构：
//   内环执行频率 500 Hz (dt = 2 ms)，策略网络推理频率 50 Hz (每 10 个内环周期更新一次动作)。

#include <array>
#include <cstddef>
#include <cstdint>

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
  kChassisOnly = 0,  // balance_chassis_description (5 x 25D = 125D -> 6D)
  kFullVehicle = 1,  // balance_full_vehicle_description (5 x 29D = 145D -> 6D)
};

enum class RlEnvelopeMode : std::uint8_t {
  kDirectedCorner15 = 0,  // ChassisOnly: 同向速度拐点 85% 空载转速线性降额
  kLinearSymmetric = 1,   // FullVehicle: 按 |dq| 线性降额
};

enum class RlMode : std::uint8_t {
  kDisabled = 0,   // 未使能（零力矩安全态）
  kSoftStart = 1,  // 软启动缓升阶段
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
};

// 神经网络前向推理回调：输入长度为 obs_dim (125 或 145) 的连续观测，输出 6 维动作。
using RlInferFn = bool (*)(void* ctx, const float* obs, std::size_t obs_dim,
                           std::array<float, kRlActionDim>& action_out);

struct RlChassisParams {
  RlModelKind model_kind = RlModelKind::kChassisOnly;
  RlEnvelopeMode envelope_mode = RlEnvelopeMode::kDirectedCorner15;

  // 控制节拍：500 Hz 内环 / 10 分频 = 50 Hz 策略推理
  std::uint32_t policy_decimation = 10;
  std::uint32_t soft_start_steps = 250;  // 0.5 s @ 500 Hz（设为 0 则立即切入全量输出）

  // 名义站立髋角 [LF, LR, RF, RR] (rad) 与静态重力/氮气弹簧平衡前馈力矩 (N·m)
  std::array<float, kRlNumHips> nom_hips{0.425f, -0.225f, 0.425f, -0.225f};
  std::array<float, kRlNumHips> hip_ff{5.2003270f, -5.7378668f, 5.1966265f, -5.7237352f};
  // 无氮气弹簧模型按期望高度偏移 dz 对静态前馈力矩进行线性补偿:
  //   ff_scale = Clamp(1 - hip_ff_dz_gain * dz, hip_ff_dz_scale_min, hip_ff_dz_scale_max)
  float hip_ff_dz_gain = 0.0f;
  float hip_ff_dz_scale_min = 0.70f;
  float hip_ff_dz_scale_max = 1.30f;

  // 关节空间阻抗与位置映射参数
  float hip_kp = 45.0f;
  float hip_kd = 1.4f;
  float hip_span = 0.45f;
  float hip_target_min = -0.80f;
  float hip_target_max = 0.80f;
  // 同侧前后髋角差 q_front - q_rear 限幅，防止五连杆进入奇异/反膝死点
  float pair_diff_min = -1.20f;
  float pair_diff_max = 1.10f;

  // 电机速度-力矩外特性包络参数（与训练环境严格一致）
  float model_hip_peak_torque = 24.96f;
  float model_hip_no_load_speed = 23.0383f;
  float model_wheel_peak_torque = 4.1633f;
  float model_wheel_cmd_scale = 4.2f;  // FullVehicle: wheel_cmd = 4.2 * a
  float model_wheel_no_load_speed = 61.35f;

  // 实车硬件物理上限（小米一代 MIT 力矩帧量程 ±18 N·m，M3508+15.8:1 ±4.1633 N·m）
  float hw_hip_torque_limit = 18.0f;
  float hw_wheel_torque_limit = 4.1633f;
  float torque_scale = 1.0f;  // 调试安全总增益 [0, 1]

  // 观测限幅与指令限幅
  float obs_clip = 20.0f;
  float max_cmd_vx = 2.0f;    // m/s
  float max_cmd_wz = 4.0f;    // rad/s
  float min_cmd_dz = -0.05f;  // m
  float max_cmd_dz = 0.06f;   // m

  // 安全保护阈值
  float start_min_up_z = 0.70f;  // 允许启动的最小 cos(tilt) (~45°)，躺地时拒绝暴力起立
  float run_min_up_z = 0.50f;    // 运行中倾倒切断阈值 cos(tilt) (60°)
  float hard_hip_angle_limit = 1.35f;
  float hard_pair_diff_min = -1.55f;
  float hard_pair_diff_max = 1.45f;
};

struct RlChassisState {
  std::array<float, 3> gyro_body{0.0f, 0.0f, 0.0f};     // 机体系角速度 (rad/s)
  std::array<float, 3> up_in_body{0.0f, 0.0f, 1.0f};    // 世界 +Z 在机体系投影，直立为 [0,0,+1]
  std::array<float, kRlNumHips> q_hip{0.0f, 0.0f, 0.0f, 0.0f};    // 髋关节角 (rad)
  std::array<float, kRlNumHips> dq_hip{0.0f, 0.0f, 0.0f, 0.0f};   // 髋关节角速度 (rad/s)
  std::array<float, kRlNumWheels> dq_wheel{0.0f, 0.0f};           // 轮输出轴角速度 (rad/s)

  // 云台相对状态（仅 FullVehicle 29D 模型使用；未装云台时保持全 0 即得 [sin=0, cos=1, 0, 0]）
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

struct RlChassisOutput {
  RlMode mode = RlMode::kDisabled;
  RlFault fault = RlFault::kNone;
  bool policy_updated = false;   // 本拍是否执行了 50 Hz 神经网络推理
  float soft_start_alpha = 0.0f; // [0, 1]

  // 关节空间期望角度/增益/前馈（供 MIT 阻抗模式直接在电机 20kHz FOC 内执行）
  std::array<float, kRlNumHips> q_hip_target{0.0f, 0.0f, 0.0f, 0.0f};
  std::array<float, kRlNumHips> tau_hip_ff{0.0f, 0.0f, 0.0f, 0.0f};
  float hip_kp = 0.0f;
  float hip_kd = 0.0f;

  // 经速度-力矩包络与硬件限幅后的等效闭环力矩（供 MIT 纯力矩模式或监控使用）
  std::array<float, kRlNumHips> tau_hip{0.0f, 0.0f, 0.0f, 0.0f};
  std::array<float, kRlNumWheels> tau_wheel{0.0f, 0.0f};
};

// 返回与 MC02-Infantry-RL 训练脚本严格一致的模型预设参数
RlChassisParams PresetRlChassisParams(RlModelKind kind);

std::size_t RlFrameDim(RlModelKind kind);
std::size_t RlObsDim(RlModelKind kind);
const char* RlModelKindName(RlModelKind kind);
const char* RlModeName(RlMode mode);
const char* RlFaultName(RlFault fault);

class RlChassisController {
 public:
  explicit RlChassisController(
      const RlChassisParams& params = PresetRlChassisParams(RlModelKind::kChassisOnly));

  void Reset();

  // 仅允许在未使能/故障停机态切换参数或模型类型；若在运行态调用会先强制切回 Disabled。
  void SetParams(const RlChassisParams& params);
  const RlChassisParams& Params() const { return params_; }

  void SetTorqueScale(float scale);
  float TorqueScale() const { return params_.torque_scale; }

  // 500 Hz 主步进函数
  RlChassisOutput Step(const RlChassisState& state, const RlChassisCommand& cmd,
                       RlInferFn infer_fn, void* infer_ctx);

  // 构造单帧观测（用于诊断命令或单测直接核对 25D / 29D 向量）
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

 private:
  RlFault CheckSafety(const RlChassisState& state, bool starting) const;
  void InitHistoryWithFrame(const std::array<float, kRlFullFrameDim>& frame,
                            std::size_t frame_dim);
  void PushHistoryFrame(const std::array<float, kRlFullFrameDim>& frame,
                        std::size_t frame_dim);
  std::array<float, kRlNumHips> ComputeHipTargets(
      const std::array<float, kRlActionDim>& action) const;

  RlChassisParams params_{};
  RlMode mode_ = RlMode::kDisabled;
  RlFault fault_ = RlFault::kNone;
  bool history_initialized_ = false;
  std::uint32_t decimation_counter_ = 0;
  std::uint32_t soft_start_counter_ = 0;
  std::uint32_t policy_steps_ = 0;
  std::array<float, kRlNumHips> q_start_{0.0f, 0.0f, 0.0f, 0.0f};
  std::array<float, kRlActionDim> last_action_{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  std::array<float, kRlMaxObsDim> obs_history_{};
};

}  // namespace control
