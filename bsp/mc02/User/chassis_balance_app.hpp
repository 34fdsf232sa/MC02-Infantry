#pragma once

// DM-MC02 底盘强化学习平衡控制应用层（500 Hz FreeRTOS 控制任务 + 50 Hz W8A16 策略推理）。
//
// 安全准则：
//   1. 上电持续分拍查询四髋位置，保持未解锁，零增益、零前馈；
//   2. DS5 在线并按住 L1 直接进入 RL 启动，或 rl run 台架定时运行。任一传感器超时、倾角超限或松开使能键，
//      立即输出零力矩并下发关节失能帧；
//   3. 500 Hz 控制循环采用 vTaskDelayUntil 严格定周期调度，CAN 发送路径全程非阻塞。

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "main.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include "libxr.hpp"
#include "stm32_canfd.hpp"

#include "control/mahony_ahrs.hpp"
#include "control/rl_chassis_controller.hpp"
#include "drivers/bmi088_codec.hpp"
#include "drivers/chassis_safety_gate.hpp"
#include "drivers/dji_motor.hpp"
#include "drivers/hip_can_scheduler.hpp"
#include "drivers/mit_motor.hpp"
#include "ds5_remote/mc02_receiver.hpp"
#include "rl_policy_runner.hpp"
#include "hip_floor.hpp"
#include "standup_monitor.hpp"

namespace mc02_rl {

enum class MitExecMode : std::uint8_t {
  kImpedance = 0,   // 默认：目标角 + Kp/Kd + 前馈下发至电机端 20 kHz FOC 闭环
  kPureTorque = 1,  // 纯力矩：MCU 端 500 Hz 计算完整 PD 与速度包络后以 kp=0,kd=0,tau 下发
};

enum class EnableStepStatus : std::uint8_t {
  kOk = 0,
  kStopped = 1,
  kTxFailed = 2,
  kFeedbackMissing = 3,
};

enum class ActiveTxStatus : std::uint8_t {
  kOk = 0,
  kStopped = 1,
  kHipTxFailed = 2,
  kWheelTxFailed = 3,
};

enum class WheelZeroStatus : std::uint8_t {
  kOk = 0,
  kStopped = 1,
  kMissingRoute = 2,
  kTxFailed = 3,
};

using RemoteStateGetter = ds5_remote::RemoteState (*)(void* ctx, std::uint32_t now_ms);

struct ImuSnapshot {
  bool init_ok = false;
  bool online = false;
  std::uint8_t acc_chip_id = 0;
  std::uint8_t gyro_chip_id = 0;
  std::uint32_t last_update_ms = 0;
  std::array<float, 3> gyro_raw_bias{0.0f, 0.0f, 0.0f};
  std::array<float, 3> acc_body{0.0f, 0.0f, 0.0f};
  std::array<float, 3> gyro_body{0.0f, 0.0f, 0.0f};
  std::array<float, 3> up_in_body{0.0f, 0.0f, 1.0f};
  control::Quaternion quat{1.0f, 0.0f, 0.0f, 0.0f};
  control::EulerRpy rpy{};
};

struct HipMotorFeedbackSlot {
  drivers::MitFeedback fb{};
  std::uint32_t last_ms = 0;
  std::uint32_t rx_count = 0;
  std::uint8_t bus = 0;
  bool seen = false;
  std::atomic<bool> bus_known{false};
  std::atomic<std::uint8_t> known_bus{0};
  std::atomic<bool> heartbeat_seen{false};
  std::atomic<std::uint32_t> heartbeat_last_ms{0};

  // Standard 0x006 frames matching this hip before DLC and MIT filtering.
  std::uint32_t raw_rx_count = 0;
  std::uint32_t raw_last_ms = 0;
  std::uint32_t heartbeat_count = 0;
  std::uint32_t setup_count = 0;
  std::uint32_t setup_last_ms = 0;
  std::uint32_t query_enqueue_count = 0;
  std::uint32_t query_fail_count = 0;
  drivers::RejectedHipFrame rejected{};
  drivers::CanPayload raw_data{};
  std::uint8_t raw_dlc = 0;
  std::uint8_t raw_bus = 0;
};

struct WheelMotorFeedbackSlot {
  drivers::DjiFeedback fb{};
  std::uint32_t last_ms = 0;
  std::uint32_t rx_count = 0;
  std::uint8_t bus = 0;
  bool seen = false;
};

struct TelemetrySnapshot {
  ImuSnapshot imu{};
  control::RlChassisState state{};
  control::RlChassisCommand cmd{};
  control::RlChassisOutput out{};
  std::array<float, control::kRlActionDim> last_action{};
  std::uint32_t loop_ticks = 0;
  std::uint32_t loop_hz = 0;
  bool motors_hw_enabled = false;
};

struct Ds5FeedbackHint {
  std::uint8_t r = 0;
  std::uint8_t g = 180;
  std::uint8_t b = 255;
  std::uint8_t rumble_weak = 0;
  std::uint8_t rumble_strong = 0;
  std::uint8_t fault_code = 0;
};

class ChassisBalanceApp {
 public:
  static constexpr std::size_t kCanBusCount = 3;
  // Hard bus isolation defaults: FDCAN1 (bus 0) = hips, FDCAN2 (bus 1) = wheels + M2006 ID5,
  // FDCAN3 (bus 2) = inter-board / spare. Mask 0x07 preserves dynamic mode if overridden.
  static constexpr std::uint8_t kHipAllowedBusMask = 0x01U;
  static constexpr std::size_t kWheelDedicatedBus = 1U;
  static constexpr std::uint8_t kAuxM2006EscId = drivers::kM2006AuxEscId;

  ChassisBalanceApp();

  void Start(LibXR::CAN* can0, LibXR::CAN* can1, LibXR::CAN* can2,
             RemoteStateGetter remote_fn, void* remote_ctx);

  // 由 FDCAN 接收中断回调直接调用，无阻塞、无动态分配。任务侧短临界区拷贝快照。
  void OnCanIsr(std::size_t bus, std::uint32_t id, bool extended, const std::uint8_t* data,
                std::uint8_t dlc, std::uint32_t now_ms);

  // 供 selftest 等偶发命令借用 SPI2 总线，避免与 500 Hz BMI088 轮询冲突
  bool AcquireSpi2(std::uint32_t timeout_ms = 50);
  void ReleaseSpi2(bool request_reinit = false);
  bool IsArmed() const { return armed_.load(std::memory_order_acquire); }
  bool ClaimExternalCan();
  void ReleaseExternalCan();

  // Pico 2 W <-> Android 50 Hz 遥测打包、非阻塞校准/控制指令处理与异步 ACK 轮询
  std::array<std::uint8_t, sizeof(ds5_telemetry_frame_t)> BuildTelemetryFrame(
      std::uint8_t seq, const ds5_remote::RemoteState& ds5_state, std::uint32_t now_ms) const;
  bool HandleAppCommand(const ds5_app_cmd_frame_t& cmd, std::uint32_t now_ms,
                        std::array<std::uint8_t, sizeof(ds5_ack_frame_t)>& ack_out);
  std::uint8_t ReadHipDiagnostic(
      const ds5_app_cmd_frame_t& cmd, std::uint32_t now_ms,
      std::array<std::uint8_t, sizeof(ds5_ack_frame_t)>& ack_out,
      std::uint8_t (&text)[DS5_CLI_RX_CHUNK_BYTES]);
  bool PollAsyncAck(std::uint32_t now_ms,
                    std::array<std::uint8_t, sizeof(ds5_ack_frame_t)>& ack_out);
  Ds5FeedbackHint GetDs5FeedbackHint(const ds5_remote::RemoteState& ds5_state) const;

  static int CliCommand(ChassisBalanceApp* app, int argc, char** argv);

 private:
  static void TaskEntry(void* arg);
  void TaskLoop();

  // 板载 BMI088 SPI2 底层驱动
  bool InitBmi088Hardware();
  bool CalibrateBmi088GyroAndLevel(std::uint32_t samples = 200);
  bool PollBmi088Step(float dt, std::uint32_t now_ms);

  // CAN 收发辅助（零阻塞）
  bool ReadHipSnapshot(std::size_t idx, drivers::MitFeedback& out, std::uint32_t& last_ms,
                       std::uint8_t& bus, std::uint32_t& count) const;
  bool ReadWheelSnapshot(std::size_t idx, drivers::DjiFeedback& out, std::uint32_t& last_ms,
                         std::uint8_t& bus, std::uint32_t& count) const;
  std::uint32_t CollectOnlineMotorMask(std::uint32_t now_ms) const;
  std::size_t DefaultHipBus() const;
  std::size_t DefaultWheelBus() const;
  void RequestHipPing(bool broadcast_unknown_buses);
  std::uint8_t PickScheduledHipMask(std::uint8_t candidate_mask,
                                    std::array<std::size_t, control::kRlNumHips>& buses_out);
  bool StopRequestedLocked() const;
  bool IsBusyForConfigMutationLocked(bool allow_armed = false) const;
  bool FloorBusyLocked(std::uint32_t now_ms) const;
  bool StartFloor(const ds5_app_cmd_frame_t& cmd, std::uint32_t now_ms, bool cli,
                  ds5_remote::floor::Ack& ack);
  void StepFloorLocked(std::uint32_t now_ms);
  void ApplyModelLocked(control::RlChassisParams& p);
  void MarkConfigModifiedLocked(bool clear_profile);
  void StartPacedDisable();
  EnableStepStatus StepPacedEnable();
  EnableStepStatus StepPacedWarmupQuery();
  std::uint8_t StepPacedHipPing(std::uint8_t candidate_hip_mask, bool broadcast_unknown_buses);
  WheelZeroStatus SendZeroWheelCurrents(bool send_fallback_if_unseen = true,
                                        bool require_all_wheels = false);
  ActiveTxStatus SendActiveControl(const control::RlChassisOutput& out);
  std::uint32_t CurrentCmdSeq(std::uint32_t now_ms) const;
  bool ApplySafeProfileLocked(int idx);
  const char* ActiveProfileName() const;

  bool TryCopyTelemetry(TelemetrySnapshot& out, std::uint32_t timeout_ms = 50U) const;
  TelemetrySnapshot CopyTelemetry() const;

  // CLI 子命令
  void PrintStatus();
  int CmdBench(int argc, char** argv);
  int CmdDiag(int argc, char** argv);
  int CmdModel(int argc, char** argv);
  int CmdMode(int argc, char** argv);
  int CmdProfile(int argc, char** argv);
  int CmdTune(int argc, char** argv);
  int CmdDump();
  int CmdTrace(int argc, char** argv);
  control::RlFault StartFaultLocked(std::uint32_t now_ms) const;
  int CmdZero(int argc, char** argv);
  int CmdScale(int argc, char** argv);
  int CmdMitMode(int argc, char** argv);
  int CmdWheelMap(int argc, char** argv);
  int CmdImuMap(int argc, char** argv);
  int CmdRunTimed(int argc, char** argv);
  void DisarmAndStop();

  std::array<LibXR::CAN*, kCanBusCount> can_{nullptr, nullptr, nullptr};
  RemoteStateGetter remote_fn_ = nullptr;
  void* remote_ctx_ = nullptr;

  // 硬件映射参数（仅在未解锁态由 CLI 修改）
  drivers::MitRange hip_range_{12.5f, 45.0f, 18.0f};
  std::array<std::uint8_t, control::kRlNumHips> hip_ids_{5, 3, 4, 2};  // [LF, LR, RF, RR]
  std::array<float, control::kRlNumHips> hip_signs_{-1.0f, -1.0f, 1.0f, 1.0f};
  // 由实车 chassistest 站立标定值 {LF:32093, LR:28147, RF:33440, RR:37386} 与 nom_hips 推导的零点偏移
  std::array<float, control::kRlNumHips> hip_zero_offsets_{0.1679f, -1.9874f, -0.1683f, 1.9870f};

  std::array<std::uint8_t, control::kRlNumWheels> wheel_esc_ids_{2, 4};  // [L, R]
  std::array<float, control::kRlNumWheels> wheel_signs_{1.0f, -1.0f};
  float wheel_gear_ratio_ = drivers::kM3508WheelDefaultGearRatio;

  drivers::ImuAxisMap imu_axis_map_{};
  float teleop_max_vx_ = 1.2f;   // DS5 满杆前进速度 (m/s)
  float teleop_max_wz_ = 2.4f;   // DS5 满杆转向角速度 (rad/s)
  float teleop_max_dz_ = 0.05f;  // DS5 扳机高度调节量 (m)

  // 运行时组件
  RlPolicyRunner policy_runner_{};
  control::MahonyAhrs ahrs_{};
  control::RlChassisController controller_{};
  MitExecMode mit_exec_mode_ = MitExecMode::kPureTorque;

  // 线程间同步与状态快照
  mutable SemaphoreHandle_t spi_mutex_ = nullptr;
  StaticSemaphore_t spi_mutex_buf_{};
  mutable SemaphoreHandle_t ctrl_mutex_ = nullptr;
  StaticSemaphore_t ctrl_mutex_buf_{};

  TaskHandle_t task_handle_ = nullptr;
  StaticTask_t task_tcb_{};
  std::array<StackType_t, 2048> task_stack_{};

  std::array<HipMotorFeedbackSlot, control::kRlNumHips> hip_slots_{};
  std::array<WheelMotorFeedbackSlot, control::kRlNumWheels> wheel_slots_{};
  WheelMotorFeedbackSlot aux_m2006_slot_{};
  std::array<std::atomic<bool>, kCanBusCount> bus_rx_seen_{};

  ImuSnapshot imu_state_{};
  TelemetrySnapshot telemetry_{};
  StartWindow start_window_{};
  control::RlFault start_check_ = control::RlFault::kStartFeedback;
  std::atomic<std::uint32_t> rejected_hips_{0};
  std::uint8_t sent_hips_ = 0;
  bool trace_running_ = false;

  bool bench_override_active_ = false;
  std::uint32_t bench_end_ms_ = 0;
  control::RlChassisCommand bench_cmd_{};

  drivers::HipCanScheduler hip_tx_scheduler_{};
  drivers::DeadmanGate deadman_gate_{};
  drivers::StopGenerationGate stop_gen_{};
  drivers::DisableRetryTracker disable_tracker_{};
  drivers::WarmupFeedbackGate warmup_fb_gate_{};
  control::RlFault last_fault_ = control::RlFault::kNone;
  std::uint32_t latest_cmd_seq_ = 0U;
  std::uint32_t active_run_gen_ = 0U;
  std::uint32_t active_tx_fail_count_ = 0U;
  std::uint32_t config_version_ = 0U;
  std::atomic<std::uint32_t> active_prep_count_{0U};

  std::uint32_t warmup_ticks_remaining_ = 0;
  std::uint32_t idle_ping_div_ = 0;
  std::uint32_t diagnostic_poll_until_ms_ = 0U;
  std::uint8_t diagnostic_poll_mask_ = 0x0FU;
  std::uint32_t diagnostic_poll_interval_ms_ = 8U;
  std::uint8_t pending_clear_hip_mask_ = 0U;
  std::array<std::uint8_t, control::kRlNumHips> pending_clear_bus_{};
  std::array<std::uint32_t, control::kRlNumHips> pending_clear_ms_{};
  std::array<std::array<std::uint32_t, 27>, kCanBusCount> can_diag_cache_{};
  std::array<std::array<std::uint32_t, 18>, kCanBusCount> can_extra_diag_cache_{};
  std::array<std::uint32_t, 2U * kCanBusCount> can_diag_cache_ms_{};
  std::array<bool, 2U * kCanBusCount> can_diag_cache_valid_{};
  std::uint8_t enable_hip_mask_ = 0U;
  std::uint8_t enabled_hip_mask_ = 0U;
  std::array<std::uint8_t, control::kRlNumHips> enabled_hip_buses_{
      drivers::DisableRetryTracker::kUnknownBus, drivers::DisableRetryTracker::kUnknownBus,
      drivers::DisableRetryTracker::kUnknownBus, drivers::DisableRetryTracker::kUnknownBus};
  std::uint8_t active_wheel_bus_mask_ = 0U;
  bool motors_hw_enabled_ = false;
  int active_profile_idx_ = -1;
  int default_run_s_ = 6;

  std::atomic<bool> started_{false};
  std::atomic<bool> external_can_owner_{false};
  std::atomic<bool> armed_{false};
  std::atomic<bool> disarm_cleanup_req_{false};
  std::atomic<bool> imu_reinit_req_{false};
  std::atomic<bool> imu_recal_req_{false};

  std::atomic<std::uint32_t> ping_req_seq_{0};
  std::atomic<std::uint32_t> ping_bcast_seq_{0};
  std::uint32_t last_ping_req_seq_ = 0U;
  std::uint32_t last_ping_bcast_seq_ = 0U;
  std::uint8_t pending_ping_mask_ = 0U;
  bool pending_ping_broadcast_ = false;

  // 非阻塞 App 异步校准命令跟踪（避免在 2 ms Timer 线程中 Sleep 等待 SPI/CAN）
  std::atomic<bool> async_imu_ack_waiting_{false};
  std::uint8_t async_imu_seq_ = 0;
  std::uint8_t async_imu_cmd_id_ = 0;
  std::atomic<bool> async_imu_ack_ready_{false};
  std::array<std::uint8_t, sizeof(ds5_ack_frame_t)> async_imu_ack_bytes_{};

  // Only the control task completes a capture. Serial and CLI have separate ACK mailboxes.
  floor::Capture floor_capture_{};
  ds5_remote::floor::Requests floor_requests_{};
  ds5_remote::floor::Ack floor_ack_{}, floor_cli_ack_{};
  std::atomic<bool> floor_ready_{false}, floor_cli_ready_{false};
  std::atomic<bool> imu_calibrating_{true}, floor_estop_{false};
  bool floor_active_ = false, floor_cli_ = false;
  std::uint8_t floor_seq_ = 0, floor_op_ = 0;
  std::uint32_t floor_gen_ = 0, floor_cfg_ = 0;

  std::atomic<bool> pending_hip_zero_capture_{false};
  std::uint8_t pending_hip_zero_seq_ = 0;
  std::uint32_t pending_hip_zero_deadline_ms_ = 0;
  std::uint32_t pending_hip_zero_gen_ = 0;
  std::uint32_t pending_hip_zero_cfg_ver_ = 0;

  std::atomic<bool> pending_timed_run_{false};
  std::uint8_t pending_timed_run_seq_ = 0U;
  std::uint32_t pending_timed_run_deadline_ms_ = 0U;
  std::uint32_t pending_timed_run_gen_ = 0U;
  std::uint32_t pending_timed_run_cfg_ver_ = 0U;
  int pending_timed_run_dur_ms_ = 0;
  control::RlChassisCommand pending_timed_run_cmd_{};
};

}  // namespace mc02_rl
