#pragma once

// MC02 v6.3 0N 无气弹簧轮腿起身与交接控制器（严格对齐 MC02-Infantry-RL deploy/standup_modes/lqr_standup_controller.py）。
// 纯 C++20 算法，零堆分配，无 HAL/RTOS 依赖；内部采用双精度 Horner 多项式保证与离线闭链标定完全一致。

#include <array>
#include <cstddef>
#include <cstdint>

namespace control {

inline constexpr std::size_t kLqrNumHips = 4u;
inline constexpr std::size_t kLqrNumWheels = 2u;
inline constexpr std::size_t kLqrActionDim = 6u;
inline constexpr std::size_t kLqrFrameDim = 29u;
inline constexpr std::size_t kLqrHistoryLen = 5u;
inline constexpr std::size_t kLqrObsDim = kLqrFrameDim * kLqrHistoryLen;  // 145
inline constexpr std::size_t kLqrMaxPendingSteps = 32u;

inline constexpr std::array<double, kLqrNumHips> kXmlNomHips{
    0.425, -0.225, 0.425, -0.225};
inline constexpr std::array<double, kLqrNumHips> kActorNomHipsHeadless{
    0.4264485633551278, -0.23181598381602894, 0.4264647705100985, -0.23071283760827294};
inline constexpr std::array<double, kLqrNumHips> kChassisFfHeadless{
    6.907373484692932, -7.860543311407806, 7.06245333153565, -8.057183939105686};
inline constexpr std::array<double, kLqrNumHips> kActorNomHipsFull{
    0.4099213654084976, -0.24506667006953584, 0.4099375725125332, -0.24396352376926714};
inline constexpr std::array<double, kLqrNumHips> kChassisFfFull{
    8.2129, -9.0951, 8.3367, -9.2452};

inline constexpr double kWheelRadiusM = 0.075;
inline constexpr double kHipPeakNm = 26.0 * 0.96;  // 24.96 Nm
inline constexpr double kHipSpeedLimitRadS = 23.0383;
inline constexpr double kWheelOutputCapNm = 4.1633;  // min(4.2, 0.31 * 15.8 * 0.85)
inline constexpr double kWheelNoLoadRadS = 61.35;

struct LqrStandupParams {
  bool headless = true;
  double ramp_s = 1.15;
  double nominal_dt = 0.0;  // 名义控制周期 (s)；<=0 时沿用首拍 dt
  double delay_s = 0.0;     // 单向传输延时 (s), [0.0, 0.020]
  double hip_soft_limit_nm = 23.8;
  double hip_kp = 20.0;
  double hip_kd = 0.85;
  double fold_kp = 25.0;
  double fold_kd = 2.0;
  double sync_kp = 24.0;
  double sync_kd = 0.5;
  double roll_kp = 3.0;
  double roll_kd = 0.3;
  double turn_yaw_kd = 0.16;
  double turn_side_kp = 2.5;
  double turn_side_kd = 0.08;
};

struct LqrStandupOutput {
  bool valid = false;
  std::array<double, kLqrActionDim> tau_chassis{};
  std::array<double, kLqrNumHips> q_ref_hip{};
  double L0_est = 0.0;
  double pitch_rad = 0.0;
  double roll_rad = 0.0;
  double v_est = 0.0;
  double stagger_m = 0.0;
  double elapsed_s = 0.0;
  double stable_s = 0.0;
  bool ready_for_rl_walk = false;
};

// 电机速度-力矩包络限幅（对应 lqr_standup_controller.py limits）
std::array<double, kLqrActionDim> ApplyMotorLimits(
    const std::array<double, kLqrActionDim>& tau,
    const std::array<double, kLqrNumHips>& dq,
    const std::array<double, kLqrNumWheels>& dw,
    double hip_soft_limit = 23.8);

// 500 Hz / 200 Hz 局部 RL 力矩端点（对应 lqr_standup_controller.py actor_torque）
std::array<double, kLqrActionDim> ComputeLqrActorTorque(
    const std::array<double, kLqrActionDim>& action,
    const std::array<double, kLqrNumHips>& q,
    const std::array<double, kLqrNumHips>& dq,
    const std::array<double, kLqrNumWheels>& dw,
    double dh = 0.0,
    bool headless = true);

// Route 2 平滑切换混合（对应 lqr_standup_controller.py blend_walk）
std::array<double, kLqrActionDim> BlendStandAndWalk(
    const std::array<double, kLqrActionDim>& stand_tau,
    const std::array<double, kLqrActionDim>& walk_tau,
    double since_switch_s,
    const std::array<double, kLqrNumHips>& dq,
    const std::array<double, kLqrNumWheels>& dw,
    double duration_s = 0.20,
    double hip_soft_limit = 23.8);

// 5 帧 29D 最旧优先历史环形缓冲（含 LQR 起身阶段的逆向动作重建）
class WalkHistoryBuffer {
 public:
  explicit WalkHistoryBuffer(bool headless = true) { Reset(headless); }

  void Reset(bool headless);
  bool Headless() const { return headless_; }
  bool Full() const { return count_ == kLqrHistoryLen; }
  std::size_t Count() const { return count_; }

  // 返回是否已填满 5 帧；写满后 obs_out() 为最旧到最新的 145D float32 向量
  bool Push(const std::array<double, 3>& up_in_body,
            const std::array<double, 3>& gyro_body,
            const std::array<double, kLqrNumHips>& q,
            const std::array<double, kLqrNumHips>& dq,
            const std::array<double, kLqrNumWheels>& dw,
            double gimbal_yaw = 0.0,
            double gimbal_pitch = 0.0,
            double gimbal_yaw_rate = 0.0,
            double cmd_vx = 0.0,
            double cmd_wz = 0.0,
            double cmd_dh = 0.0);

  void RecordApplied(const std::array<double, kLqrActionDim>& tau,
                     const std::array<double, kLqrNumHips>& q,
                     const std::array<double, kLqrNumHips>& dq);

  void SetLastAction(const std::array<double, kLqrActionDim>& action);
  const std::array<double, kLqrActionDim>& LastAction() const { return last_action_; }
  const std::array<float, kLqrObsDim>& Obs() const { return obs_; }

 private:
  bool headless_ = true;
  std::size_t count_ = 0u;
  std::array<float, kLqrObsDim> obs_{};
  std::array<double, kLqrActionDim> last_action_{};
};

// Route 2 在线 LQR + VMC 起身平衡控制器（50..200 Hz 步进）
class LQRStandupController {
 public:
  explicit LQRStandupController(const LqrStandupParams& params = LqrStandupParams{});

  void Reset(const LqrStandupParams& params);
  void Reset();
  void OverrideLastPendingTorque(const std::array<double, kLqrActionDim>& applied_tau);
  const LqrStandupParams& Params() const { return params_; }

  LqrStandupOutput Step(const std::array<double, 3>& up_in_body,
                        const std::array<double, 3>& gyro_body,
                        const std::array<double, kLqrNumHips>& q_hip,
                        const std::array<double, kLqrNumHips>& dq_hip,
                        const std::array<double, kLqrNumWheels>& dq_wheel,
                        double dt);

 private:
  LqrStandupParams params_{};
  bool started_ = false;
  bool unloaded_ = false;
  bool has_since_ = false;

  std::array<double, kLqrNumHips> start_q_{};
  std::array<double, kLqrNumHips> prev_q_{};
  std::array<double, kLqrNumHips> prev_dq_{};
  double prev_pitch_ = 0.0;
  double prev_roll_ = 0.0;
  double prev_gx_ = 0.0;
  double prev_gy_ = 0.0;

  double elapsed_ = 0.0;
  double x_wheel_ = 0.0;
  double stable_ = 0.0;
  double since_ = 0.0;

  std::size_t pending_count_ = 0u;
  std::array<std::array<double, kLqrActionDim>, kLqrMaxPendingSteps> pending_{};
  std::array<double, kLqrMaxPendingSteps> pending_dt_{};
};

}  // namespace control
