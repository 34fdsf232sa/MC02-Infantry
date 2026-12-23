#include "chassis_balance_app.hpp"
#include "ds5_remote/stand_preflight.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>

#include "main.h"
#include "stm32_timebase.hpp"

extern SPI_HandleTypeDef hspi2;
extern "C" int mc02_fdcan_tx_idle(std::uint32_t bus);
extern "C" int mc02_fdcan_snapshot(std::uint32_t bus, std::uint32_t out[17]);
extern "C" int mc02_fdcan_tx_snapshot(std::uint32_t bus, std::uint32_t out[8]);
extern "C" int mc02_fdcan_error_snapshot(std::uint32_t bus, std::uint32_t out[2]);
extern "C" int mc02_fdcan_clear_snapshot(std::uint32_t bus, std::uint32_t out[8]);
extern "C" int mc02_fdcan_misc_snapshot(std::uint32_t bus, std::uint32_t out[8]);
extern "C" std::uint32_t mc02_fdcan_recovery_pending_mask();
extern "C" int mc02_fdcan_recover_bus(std::uint32_t bus);

namespace mc02_rl {
namespace {

constexpr unsigned kTraceFrames = 1536;
// AXI SRAM has a NOLOAD section. Read only entries committed via trace_index.
__attribute__((section(".axi_ram.trace"), aligned(32))) ServoTrace trace_data[kTraceFrames];
static_assert(sizeof(trace_data) <= 310 * 1024);
TraceIndex<kTraceFrames> trace_index;

constexpr std::uint32_t kControlPeriodMs = 2U;  // 500 Hz
constexpr float kControlDt = 0.002f;
constexpr std::uint32_t kImuTimeoutMs = 20U;
constexpr std::uint32_t kMotorTimeoutMs = 120U;
constexpr std::uint32_t kHipHeartbeatTimeoutMs = 2000U;  // 小米关节待机心跳 ~1 Hz
constexpr std::uint32_t kHipEnableWarmupTicks = 16U;  // 32 ms：分拍发完 4 路 0xFC 使能后再节拍零增益预热
constexpr std::uint32_t kPacedPingAckWaitMs = 48U;  // 四髋每路间隔 8ms，含调度与回包余量。
constexpr std::uint32_t kStandbyHipPingIntervalMs = 8U;
constexpr std::uint32_t kStandbyWheelZeroDivider = 10U;  // 待命态 50 Hz 维持轮毂零电流
constexpr float kRadToDeg = 180.0f / 3.14159265358979323846f;

constexpr std::array<float, control::kRlNumHips> kPresetHipZeroOffsets{
    0.1679f, -1.9874f, -0.1683f, 1.9870f};
constexpr const char* kHipLabels[control::kRlNumHips] = {"LF", "LR", "RF", "RR"};
constexpr const char* kWheelLabels[control::kRlNumWheels] = {"L", "R"};

// 不依赖 newlib-nano _printf_float 的定点数格式化工具（栈占用极低且绝对确定）
void FmtFixed(char* buf, std::size_t n, float val, int decimals = 2) {
  if (!std::isfinite(val)) {
    std::snprintf(buf, n, "nan");
    return;
  }
  int scale = 100;
  if (decimals == 1) scale = 10;
  if (decimals == 3) scale = 1000;
  if (decimals == 4) scale = 10000;
  const int scaled = static_cast<int>(std::lround(val * static_cast<float>(scale)));
  const bool neg = scaled < 0;
  const int mag = neg ? -scaled : scaled;
  if (decimals == 1) {
    std::snprintf(buf, n, "%s%d.%01d", neg ? "-" : "", mag / 10, mag % 10);
  } else if (decimals == 3) {
    std::snprintf(buf, n, "%s%d.%03d", neg ? "-" : "", mag / 1000, mag % 1000);
  } else if (decimals == 4) {
    std::snprintf(buf, n, "%s%d.%04d", neg ? "-" : "", mag / 10000, mag % 10000);
  } else {
    std::snprintf(buf, n, "%s%d.%02d", neg ? "-" : "", mag / 100, mag % 100);
  }
}

bool Spi2Xfer(GPIO_TypeDef* port, std::uint16_t pin, const std::uint8_t* tx, std::uint8_t* rx,
              std::uint16_t len) {
  HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
  const HAL_StatusTypeDef st =
      HAL_SPI_TransmitReceive(&hspi2, const_cast<std::uint8_t*>(tx), rx, len, 10);
  HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
  return st == HAL_OK;
}

bool SendStdFrame(LibXR::CAN* can, std::uint32_t id, const drivers::CanPayload& payload) {
  if (can == nullptr) {
    return false;
  }
  LibXR::CAN::ClassicPack pack{};
  pack.id = id;
  pack.type = LibXR::CAN::Type::STANDARD;
  pack.dlc = 8;
  for (std::size_t i = 0; i < 8; ++i) {
    pack.data[i] = payload[i];
  }
  return can->AddMessage(pack) == LibXR::ErrorCode::OK;
}

class PrepScope {
 public:
  explicit PrepScope(std::atomic<std::uint32_t>& counter) : counter_(&counter) {}
  void AcquireLocked() {
    if (!acquired_) {
      counter_->fetch_add(1U, std::memory_order_seq_cst);
      acquired_ = true;
    }
  }
  ~PrepScope() {
    if (acquired_) {
      counter_->fetch_sub(1U, std::memory_order_seq_cst);
    }
  }
  PrepScope(const PrepScope&) = delete;
  PrepScope& operator=(const PrepScope&) = delete;

 private:
  std::atomic<std::uint32_t>* counter_;
  bool acquired_ = false;
};

struct SafeProfileDef {
  const char* name;
  control::StandupMode standup_mode;
  float torque_scale;
  float hip_lim;
  float whl_lim;
  float start_min_up_z;
  float run_min_up_z;
  float standup_timeout_s;
  float lqr_delay_s;
  int default_s;
};

constexpr std::array<SafeProfileDef, 6> kSafeProfiles{{
    {"dry6", control::StandupMode::kRlUnifiedHeadless, 0.00f, 0.0f, 0.0f, 0.966f, 0.866f, 2.5f,
     0.0f, 6},
    {"probe6", control::StandupMode::kRlUnifiedHeadless, 0.35f, 10.0f, 1.5f, 0.966f, 0.866f, 2.5f,
     0.0f, 6},
    {"stand6_safe", control::StandupMode::kRlUnifiedHeadless, 1.00f, 12.5f, 3.0f, 0.940f, 0.800f,
     3.0f, 0.0f, 6},
    {"stand8_std", control::StandupMode::kRlUnifiedHeadless, 1.00f, 15.5f, 3.8f, 0.906f, 0.766f,
     3.5f, 0.0f, 8},
    {"stand8_full", control::StandupMode::kRlUnifiedHeadless, 1.00f, 18.0f, 4.1633f, 0.866f,
     0.707f, 4.0f, 0.0f, 8},
    {"lqr8_safe", control::StandupMode::kLqrHeadless, 1.00f, 15.0f, 3.5f, 0.940f, 0.766f, 3.0f,
     0.0f, 8},
}};

int ParseSafeProfileIndex(std::string_view arg) {
  if (arg == "0" || arg == "p0" || arg == "dry6") return 0;
  if (arg == "1" || arg == "p1" || arg == "probe6") return 1;
  if (arg == "2" || arg == "p2" || arg == "stand6_safe") return 2;
  if (arg == "3" || arg == "p3" || arg == "stand8_std") return 3;
  if (arg == "4" || arg == "p4" || arg == "stand8_full") return 4;
  if (arg == "5" || arg == "p5" || arg == "lqr8_safe") return 5;
  return -1;
}

std::size_t ResolveHipBus(const HipMotorFeedbackSlot& slot, bool seen_ok, std::uint8_t seen_bus,
                          std::size_t fallback_bus) {
  if (slot.bus_known.load(std::memory_order_acquire)) {
    const std::uint8_t kb = slot.known_bus.load(std::memory_order_relaxed);
    if (kb < ChassisBalanceApp::kCanBusCount) {
      return kb;
    }
  }
  if (seen_ok && seen_bus < ChassisBalanceApp::kCanBusCount) {
    return seen_bus;
  }
  return fallback_bus;
}

}  // namespace

ChassisBalanceApp::ChassisBalanceApp()
    : controller_(control::PresetRlChassisParams(control::StandupMode::kRlUnifiedHeadless)) {
  spi_mutex_ = xSemaphoreCreateMutexStatic(&spi_mutex_buf_);
  ctrl_mutex_ = xSemaphoreCreateMutexStatic(&ctrl_mutex_buf_);
#ifdef MC02_BOOT_SAFE_PROFILE
  if (MC02_BOOT_SAFE_PROFILE >= 0 &&
      MC02_BOOT_SAFE_PROFILE < static_cast<int>(kSafeProfiles.size())) {
    ApplySafeProfileLocked(MC02_BOOT_SAFE_PROFILE);
  }
#endif
}

std::uint32_t ChassisBalanceApp::CurrentCmdSeq(std::uint32_t now_ms) const {
  if (remote_fn_ != nullptr) {
    return remote_fn_(remote_ctx_, now_ms).cmd_frame_count;
  }
  return latest_cmd_seq_;
}

bool ChassisBalanceApp::ApplySafeProfileLocked(int idx) {
  if (idx < 0 || idx >= static_cast<int>(kSafeProfiles.size())) {
    return false;
  }
  const auto& prof = kSafeProfiles[static_cast<std::size_t>(idx)];
  auto p = control::PresetRlChassisParams(prof.standup_mode);
  p.torque_scale = prof.torque_scale;
  p.hw_hip_torque_limit = prof.hip_lim;
  p.hw_wheel_torque_limit = prof.whl_lim;
  p.start_min_up_z = prof.start_min_up_z;
  p.run_min_up_z = prof.run_min_up_z;
  p.standup_timeout_s = prof.standup_timeout_s;
  p.lqr_delay_s = prof.lqr_delay_s;
  p.hard_hip_angle_limit = 0.80f;
  p.hard_pair_diff_min = -1.16f;
  p.hard_pair_diff_max = 1.06f;
  controller_.SetParams(p);
  mit_exec_mode_ = MitExecMode::kPureTorque;
  active_profile_idx_ = idx;
  default_run_s_ = prof.default_s;
  ++config_version_;
  return true;
}

// Model and route changes retain the selected hardware and pose limits, even
// after runtime tuning has cleared the profile label.
void ChassisBalanceApp::ApplyModelLocked(control::RlChassisParams& p) {
  const auto& old = controller_.Params();
  p.torque_scale = old.torque_scale;
  p.hw_hip_torque_limit = old.hw_hip_torque_limit;
  p.hw_wheel_torque_limit = old.hw_wheel_torque_limit;
  p.start_min_up_z = old.start_min_up_z;
  p.run_min_up_z = old.run_min_up_z;
  p.hard_hip_angle_limit = old.hard_hip_angle_limit;
  p.hard_pair_diff_min = old.hard_pair_diff_min;
  p.hard_pair_diff_max = old.hard_pair_diff_max;
  p.standup_timeout_s = old.standup_timeout_s;
  controller_.SetParams(p);
}

bool ChassisBalanceApp::StopRequestedLocked() const {
  return mc02_fdcan_recovery_pending_mask() != 0U ||
         floor_estop_.load(std::memory_order_acquire) ||
         !armed_.load(std::memory_order_seq_cst) ||
         disarm_cleanup_req_.load(std::memory_order_seq_cst) ||
         !stop_gen_.Matches(active_run_gen_);
}

bool ChassisBalanceApp::IsBusyForConfigMutationLocked(bool allow_armed) const {
  return (!allow_armed && (armed_.load(std::memory_order_seq_cst) || bench_override_active_)) ||
         external_can_owner_.load(std::memory_order_acquire) ||
         floor_active_ ||
         pending_timed_run_.load(std::memory_order_seq_cst) ||
         pending_hip_zero_capture_.load(std::memory_order_seq_cst) ||
         (active_prep_count_.load(std::memory_order_seq_cst) > 0U) ||
         disable_tracker_.Active() || disable_tracker_.StopIncomplete() ||
         disarm_cleanup_req_.load(std::memory_order_seq_cst);
}

bool ChassisBalanceApp::ClaimExternalCan() {
  if (!ctrl_mutex_ || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) return false;
  const bool available = !IsBusyForConfigMutationLocked() && !motors_hw_enabled_ &&
                         enabled_hip_mask_ == 0U && active_wheel_bus_mask_ == 0U;
  if (available) external_can_owner_.store(true, std::memory_order_release);
  if (available) pending_clear_hip_mask_ = 0U;
  if (available) diagnostic_poll_until_ms_ = 0U;
  xSemaphoreGive(ctrl_mutex_);
  return available;
}

void ChassisBalanceApp::ReleaseExternalCan() {
  xSemaphoreTake(ctrl_mutex_, portMAX_DELAY);
  const auto now_ms = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  deadman_gate_.Latch(CurrentCmdSeq(now_ms), true);
  external_can_owner_.store(false, std::memory_order_release);
  xSemaphoreGive(ctrl_mutex_);
}

void ChassisBalanceApp::MarkConfigModifiedLocked(bool clear_profile) {
  ++config_version_;
  if (clear_profile) {
    active_profile_idx_ = -1;
    default_run_s_ = 6;
  }
}

const char* ChassisBalanceApp::ActiveProfileName() const {
  if (active_profile_idx_ >= 0 && active_profile_idx_ < static_cast<int>(kSafeProfiles.size())) {
    return kSafeProfiles[static_cast<std::size_t>(active_profile_idx_)].name;
  }
  return "custom";
}

void ChassisBalanceApp::Start(LibXR::CAN* can0, LibXR::CAN* can1, LibXR::CAN* can2,
                              RemoteStateGetter remote_fn, void* remote_ctx) {
  bool expected = false;
  if (!started_.compare_exchange_strong(expected, true)) {
    return;
  }
  can_ = {can0, can1, can2};
  remote_fn_ = remote_fn;
  remote_ctx_ = remote_ctx;

  policy_runner_.Init();
  RequestHipPing(true);

  task_handle_ = xTaskCreateStatic(&ChassisBalanceApp::TaskEntry, "rl_balance",
                                   static_cast<std::uint32_t>(task_stack_.size()), this, 5,
                                   task_stack_.data(), &task_tcb_);
}

void ChassisBalanceApp::OnCanIsr(std::size_t bus, std::uint32_t id, bool extended,
                                 const std::uint8_t* data, std::uint8_t dlc,
                                 std::uint32_t now_ms) {
  if (bus >= kCanBusCount) {
    return;
  }
  bus_rx_seen_[bus].store(true, std::memory_order_relaxed);
  if (!extended && id == 0x006U && data != nullptr && dlc > 0U) {
    if ((kHipAllowedBusMask & static_cast<std::uint8_t>(1U << bus)) == 0U) {
      return;
    }
    const auto motor_id = static_cast<std::uint8_t>(data[0] & 0x0FU);
    for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
      if (hip_ids_[k] != motor_id) continue;
      auto& slot = hip_slots_[k];
      ++slot.raw_rx_count;
      slot.raw_last_ms = now_ms;
      slot.raw_bus = static_cast<std::uint8_t>(bus);
      slot.raw_dlc = dlc;
      slot.raw_data.fill(0U);
      for (std::size_t i = 0; i < std::min<std::size_t>(dlc, 8U); ++i) {
        slot.raw_data[i] = data[i];
      }
      if (dlc != 8U) {
        slot.rejected = {slot.raw_data, now_ms, slot.rejected.count + 1U,
                         slot.raw_bus, slot.raw_dlc};
        rejected_hips_.fetch_or(1U << k, std::memory_order_release);
        return;
      }
      break;
    }
  }
  if (extended || dlc < 8U || data == nullptr) {
    return;
  }

  drivers::CanPayload payload{};
  for (std::size_t i = 0; i < 8; ++i) {
    payload[i] = data[i];
  }

  // 1) 小米铁蛋关节反馈标准帧 0x006（data[0] 低 4 位区分电机 ID）
  if (id == 0x006U && dlc == 8U) {
    if ((kHipAllowedBusMask & static_cast<std::uint8_t>(1U << bus)) == 0U) {
      return;
    }
    const std::uint8_t mid = payload[0] & 0x0FU;
    for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
      if (hip_ids_[k] != mid) continue;
      auto& slot = hip_slots_[k];
      const bool setup = drivers::IsXiaomiSetupFrame(payload);
      const bool heartbeat = drivers::IsXiaomiHeartbeatFrame(payload);
      if (!setup && !heartbeat &&
          !drivers::AcceptHipSample(payload, hip_range_, now_ms, static_cast<std::uint8_t>(bus),
                                    slot.seen, slot.fb, slot.last_ms, slot.rx_count, slot.rejected)) {
        rejected_hips_.fetch_or(1U << k, std::memory_order_release);
        return;
      }
      slot.known_bus.store(static_cast<std::uint8_t>(bus), std::memory_order_relaxed);
      slot.bus_known.store(true, std::memory_order_release);
      if (setup) {
        ++slot.setup_count;
        slot.setup_last_ms = now_ms;
        return;
      }
      if (heartbeat) {
        ++slot.heartbeat_count;
        // 过滤 ~1Hz 待机心跳签名帧 (0xFE 01 00 4C 59 4A EF)，仅刷新待机心跳时间戳而不污染 MIT 位置/速度/温度
        slot.heartbeat_last_ms.store(now_ms, std::memory_order_relaxed);
        slot.heartbeat_seen.store(true, std::memory_order_release);
        return;
      }
      slot.bus = static_cast<std::uint8_t>(bus);
      slot.seen = true;
      return;
    }
    return;
  }

  // 2) DJI C620/P630 轮电机反馈标准帧 0x201..0x208
  if (id >= 0x201U && id <= 0x208U) {
    if (bus != kWheelDedicatedBus) {
      return;
    }
    const auto esc_id = static_cast<std::uint8_t>(id - 0x200U);
    if (esc_id == kAuxM2006EscId) {
      drivers::DjiFeedback decoded{};
      if (!drivers::DecodeDjiFeedback(id, false, payload, decoded)) return;
      aux_m2006_slot_.fb = decoded;
      aux_m2006_slot_.last_ms = now_ms;
      ++aux_m2006_slot_.rx_count;
      aux_m2006_slot_.bus = static_cast<std::uint8_t>(bus);
      aux_m2006_slot_.seen = true;
      return;
    }
    for (std::size_t w = 0; w < control::kRlNumWheels; ++w) {
      if (wheel_esc_ids_[w] != esc_id) continue;
      drivers::DjiFeedback decoded{};
      if (!drivers::DecodeDjiFeedback(id, false, payload, decoded)) return;
      auto& slot = wheel_slots_[w];
      slot.fb = decoded;
      slot.last_ms = now_ms;
      ++slot.rx_count;
      slot.bus = static_cast<std::uint8_t>(bus);
      slot.seen = true;
      return;
    }
  }
}

bool ChassisBalanceApp::ReadHipSnapshot(std::size_t idx, drivers::MitFeedback& out,
                                        std::uint32_t& last_ms, std::uint8_t& bus,
                                        std::uint32_t& count) const {
  if (idx >= control::kRlNumHips) return false;
  // FDCAN IRQs have priority 5, masked by this short FreeRTOS critical section.
  // Copy the payload and its timestamp/count together without retry failures.
  taskENTER_CRITICAL();
  const auto& slot = hip_slots_[idx];
  const bool seen = slot.seen;
  out = slot.fb;
  last_ms = slot.last_ms;
  bus = slot.bus;
  count = slot.rx_count;
  taskEXIT_CRITICAL();
  return seen;
}

bool ChassisBalanceApp::ReadWheelSnapshot(std::size_t idx, drivers::DjiFeedback& out,
                                          std::uint32_t& last_ms, std::uint8_t& bus,
                                          std::uint32_t& count) const {
  if (idx >= control::kRlNumWheels) return false;
  taskENTER_CRITICAL();
  const auto& slot = wheel_slots_[idx];
  const bool seen = slot.seen;
  out = slot.fb;
  last_ms = slot.last_ms;
  bus = slot.bus;
  count = slot.rx_count;
  taskEXIT_CRITICAL();
  return seen;
}

std::uint32_t ChassisBalanceApp::CollectOnlineMotorMask(std::uint32_t now_ms) const {
  std::uint32_t mask = 0U;
  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    drivers::MitFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t bus = 0;
    const bool mit_online =
        ReadHipSnapshot(k, fb, ms, bus, cnt) &&
        drivers::SafeElapsedMs(now_ms, ms) <= kMotorTimeoutMs && fb.state < 8U;
    const bool hb_online =
        hip_slots_[k].heartbeat_seen.load(std::memory_order_acquire) &&
        drivers::SafeElapsedMs(now_ms, hip_slots_[k].heartbeat_last_ms.load(std::memory_order_relaxed)) <=
            kHipHeartbeatTimeoutMs;
    if (mit_online || hb_online) {
      mask |= (1U << k);
    }
  }
  for (std::size_t w = 0; w < control::kRlNumWheels; ++w) {
    drivers::DjiFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t bus = 0;
    if (ReadWheelSnapshot(w, fb, ms, bus, cnt) &&
        drivers::SafeElapsedMs(now_ms, ms) <= kMotorTimeoutMs) {
      mask |= (1U << (4U + w));
    }
  }
  return mask;
}

bool ChassisBalanceApp::AcquireSpi2(std::uint32_t timeout_ms) {
  if (spi_mutex_ == nullptr) return true;
  return xSemaphoreTake(spi_mutex_, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

void ChassisBalanceApp::ReleaseSpi2(bool request_reinit) {
  if (request_reinit) {
    imu_reinit_req_.store(true, std::memory_order_release);
  }
  if (spi_mutex_ != nullptr) {
    xSemaphoreGive(spi_mutex_);
  }
}

bool ChassisBalanceApp::InitBmi088Hardware() {
  HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_SET);
  vTaskDelay(pdMS_TO_TICKS(2));

  // ACC 首次 CS 上升沿切换为 SPI 模式，软复位后同样需一次 dummy 读重新激活 SPI 模式
  std::uint8_t acc_id_tx[3] = {0x80U | 0x00U, 0x00U, 0x00U};
  std::uint8_t acc_id_rx[3] = {0, 0, 0};
  Spi2Xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, acc_id_tx, acc_id_rx, 3);
  vTaskDelay(pdMS_TO_TICKS(1));

  const std::uint8_t acc_rst[2] = {0x7EU, 0xB6U};
  std::uint8_t rx2[2] = {0, 0};
  Spi2Xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, acc_rst, rx2, 2);
  vTaskDelay(pdMS_TO_TICKS(50));

  Spi2Xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, acc_id_tx, acc_id_rx, 3);
  vTaskDelay(pdMS_TO_TICKS(2));
  const bool acc_spi_ok = Spi2Xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, acc_id_tx, acc_id_rx, 3);
  const std::uint8_t acc_id = acc_id_rx[2];

  // ACC 进入 Active 模式并开启传感器：±24g (0x03), ODR=1600Hz + OSR4 145Hz 低噪滤波 (0x8C)
  const std::uint8_t acc_pwr_conf[2] = {0x7CU, 0x00U};
  const std::uint8_t acc_pwr_ctrl[2] = {0x7DU, 0x04U};
  const std::uint8_t acc_range_cfg[2] = {0x41U, static_cast<std::uint8_t>(drivers::Bmi088AccRange::k24G)};
  const std::uint8_t acc_conf_cfg[2] = {0x40U, 0x8CU};
  Spi2Xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, acc_pwr_conf, rx2, 2);
  vTaskDelay(pdMS_TO_TICKS(5));
  Spi2Xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, acc_pwr_ctrl, rx2, 2);
  vTaskDelay(pdMS_TO_TICKS(50));
  Spi2Xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, acc_range_cfg, rx2, 2);
  Spi2Xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, acc_conf_cfg, rx2, 2);
  vTaskDelay(pdMS_TO_TICKS(2));

  // GYRO 软复位与配置：±2000 dps (0x00), ODR=1000Hz BW=116Hz (0x02), Normal 模式 (0x00)
  const std::uint8_t gyro_rst[2] = {0x14U, 0xB6U};
  Spi2Xfer(GYRO_CS_GPIO_Port, GYRO_CS_Pin, gyro_rst, rx2, 2);
  vTaskDelay(pdMS_TO_TICKS(50));

  const std::uint8_t gyro_id_tx[2] = {0x80U | 0x00U, 0x00U};
  std::uint8_t gyro_id_rx[2] = {0, 0};
  const bool gyro_spi_ok = Spi2Xfer(GYRO_CS_GPIO_Port, GYRO_CS_Pin, gyro_id_tx, gyro_id_rx, 2);
  const std::uint8_t gyro_id = gyro_id_rx[1];

  const std::uint8_t gyro_range_cfg[2] = {
      0x0FU, static_cast<std::uint8_t>(drivers::Bmi088GyroRange::k2000Dps)};
  const std::uint8_t gyro_bw_cfg[2] = {0x10U, 0x02U};
  const std::uint8_t gyro_lpm_cfg[2] = {0x11U, 0x00U};
  Spi2Xfer(GYRO_CS_GPIO_Port, GYRO_CS_Pin, gyro_range_cfg, rx2, 2);
  Spi2Xfer(GYRO_CS_GPIO_Port, GYRO_CS_Pin, gyro_bw_cfg, rx2, 2);
  Spi2Xfer(GYRO_CS_GPIO_Port, GYRO_CS_Pin, gyro_lpm_cfg, rx2, 2);
  vTaskDelay(pdMS_TO_TICKS(5));

  imu_state_.acc_chip_id = acc_id;
  imu_state_.gyro_chip_id = gyro_id;
  imu_state_.init_ok = acc_spi_ok && gyro_spi_ok && (acc_id == 0x1EU) && (gyro_id == 0x0FU);
  return imu_state_.init_ok;
}

bool ChassisBalanceApp::CalibrateBmi088GyroAndLevel(std::uint32_t samples) {
  if (!imu_state_.init_ok || samples == 0U) {
    return false;
  }

  double sum[3] = {0.0, 0.0, 0.0};
  std::int16_t min_g[3] = {32767, 32767, 32767};
  std::int16_t max_g[3] = {-32768, -32768, -32768};

  const std::array<std::uint8_t, 7> g_tx{0x80U | 0x02U, 0, 0, 0, 0, 0, 0};
  std::array<std::uint8_t, 7> g_rx{};

  for (std::uint32_t i = 0; i < samples; ++i) {
    if (!Spi2Xfer(GYRO_CS_GPIO_Port, GYRO_CS_Pin, g_tx.data(), g_rx.data(), 7)) {
      return false;
    }
    const drivers::ImuRawVec3 raw = drivers::DecodeBmi088GyroSpiBurst(g_rx);
    const std::int16_t v[3] = {raw.x, raw.y, raw.z};
    for (int a = 0; a < 3; ++a) {
      sum[a] += static_cast<double>(v[a]);
      if (v[a] < min_g[a]) min_g[a] = v[a];
      if (v[a] > max_g[a]) max_g[a] = v[a];
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }

  // 若采样窗口内机体发生明显晃动（峰峰值 > ~18 dps = 300 LSB），不覆盖原有零偏以防引入固定漂移
  const bool stationary = ((max_g[0] - min_g[0]) < 300) && ((max_g[1] - min_g[1]) < 300) &&
                          ((max_g[2] - min_g[2]) < 300);
  if (stationary) {
    const double inv = 1.0 / static_cast<double>(samples);
    imu_state_.gyro_raw_bias = {
        static_cast<float>(sum[0] * inv),
        static_cast<float>(sum[1] * inv),
        static_cast<float>(sum[2] * inv),
    };
  }

  // 用当前重力方向直接初始化横滚/俯仰四元数
  const std::array<std::uint8_t, 8> a_tx{0x80U | 0x12U, 0, 0, 0, 0, 0, 0, 0};
  std::array<std::uint8_t, 8> a_rx{};
  if (Spi2Xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, a_tx.data(), a_rx.data(), 8)) {
    const auto acc_raw = drivers::DecodeBmi088AccSpiBurst(a_rx);
    const auto acc_sensor = drivers::ScaleBmi088Acc(acc_raw, drivers::Bmi088AccRange::k24G);
    const auto acc_body = imu_axis_map_.Map(acc_sensor);
    ahrs_.InitFromAccel(acc_body);
    imu_state_.acc_body = acc_body;
    imu_state_.up_in_body = ahrs_.UpInBody();
    imu_state_.quat = ahrs_.Attitude();
    imu_state_.rpy = ahrs_.RollPitchYaw();
  }
  return stationary;
}

bool ChassisBalanceApp::PollBmi088Step(float dt, std::uint32_t now_ms) {
  if (!imu_state_.init_ok) {
    return false;
  }

  const std::array<std::uint8_t, 8> a_tx{0x80U | 0x12U, 0, 0, 0, 0, 0, 0, 0};
  std::array<std::uint8_t, 8> a_rx{};
  const std::array<std::uint8_t, 7> g_tx{0x80U | 0x02U, 0, 0, 0, 0, 0, 0};
  std::array<std::uint8_t, 7> g_rx{};

  if (!Spi2Xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, a_tx.data(), a_rx.data(), 8) ||
      !Spi2Xfer(GYRO_CS_GPIO_Port, GYRO_CS_Pin, g_tx.data(), g_rx.data(), 7)) {
    return false;
  }

  const auto acc_raw = drivers::DecodeBmi088AccSpiBurst(a_rx);
  const auto gyro_raw = drivers::DecodeBmi088GyroSpiBurst(g_rx);

  const auto acc_sensor = drivers::ScaleBmi088Acc(acc_raw, drivers::Bmi088AccRange::k24G);
  const auto gyro_sensor = drivers::ScaleBmi088Gyro(gyro_raw, imu_state_.gyro_raw_bias,
                                                     drivers::Bmi088GyroRange::k2000Dps);

  const auto acc_body = imu_axis_map_.Map(acc_sensor);
  const auto gyro_body = imu_axis_map_.Map(gyro_sensor);

  ahrs_.Update(gyro_body, acc_body, dt);

  imu_state_.acc_body = acc_body;
  imu_state_.gyro_body = gyro_body;
  imu_state_.up_in_body = ahrs_.UpInBody();
  imu_state_.quat = ahrs_.Attitude();
  imu_state_.rpy = ahrs_.RollPitchYaw();
  imu_state_.last_update_ms = now_ms;
  imu_state_.online = true;
  return true;
}

std::size_t ChassisBalanceApp::DefaultHipBus() const {
  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    if (hip_slots_[k].bus_known.load(std::memory_order_acquire)) {
      const std::uint8_t b = hip_slots_[k].known_bus.load(std::memory_order_relaxed);
      if (b < kCanBusCount && (kHipAllowedBusMask & static_cast<std::uint8_t>(1U << b)) != 0U) {
        return b;
      }
    }
    drivers::MitFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t b = 0;
    if (ReadHipSnapshot(k, fb, ms, b, cnt) && b < kCanBusCount &&
        (kHipAllowedBusMask & static_cast<std::uint8_t>(1U << b)) != 0U) {
      return b;
    }
  }
  return 0U;
}

std::size_t ChassisBalanceApp::DefaultWheelBus() const {
  return kWheelDedicatedBus;
}

void ChassisBalanceApp::RequestHipPing(bool broadcast_unknown_buses) {
  if (broadcast_unknown_buses) {
    ping_bcast_seq_.fetch_add(1U, std::memory_order_release);
  } else {
    ping_req_seq_.fetch_add(1U, std::memory_order_release);
  }
}

std::uint8_t ChassisBalanceApp::StepPacedHipPing(std::uint8_t candidate_hip_mask,
                                                 bool broadcast_unknown_buses) {
  if (external_can_owner_.load(std::memory_order_acquire) || disable_tracker_.Active() ||
      disable_tracker_.StopIncomplete()) return 0U;
  std::array<bool, control::kRlNumHips> hip_bus_known{};
  std::array<std::uint8_t, control::kRlNumHips> hip_known_bus{};
  std::array<bool, kCanBusCount> bus_rx_seen{};
  std::uint8_t valid_buses = 0U;
  const auto now_ms = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  if (diagnostic_poll_until_ms_ != 0U &&
      (static_cast<std::int32_t>(diagnostic_poll_until_ms_ - now_ms) <= 0 ||
       FloorBusyLocked(now_ms))) {
    diagnostic_poll_until_ms_ = 0U;
  }
  const bool diagnostic_poll = diagnostic_poll_until_ms_ != 0U;
  if (diagnostic_poll) candidate_hip_mask &= diagnostic_poll_mask_;
  const auto ready_buses =
      hip_tx_scheduler_.ReadyIdleBuses(now_ms, diagnostic_poll ? diagnostic_poll_interval_ms_
                                                            : kStandbyHipPingIntervalMs);

  for (std::size_t b = 0; b < kCanBusCount; ++b) {
    bus_rx_seen[b] = bus_rx_seen_[b].load(std::memory_order_relaxed);
    if ((kHipAllowedBusMask & static_cast<std::uint8_t>(1U << b)) != 0U &&
        can_[b] != nullptr && mc02_fdcan_tx_idle(b) &&
        (ready_buses & (1U << b)) != 0U) {
      valid_buses = static_cast<std::uint8_t>(valid_buses | static_cast<std::uint8_t>(1U << b));
    }
  }
  if (valid_buses == 0U || (candidate_hip_mask & 0x0FU) == 0U) {
    return 0U;
  }

  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    drivers::MitFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t seen_bus = 0;
    const bool seen = ReadHipSnapshot(k, fb, ms, seen_bus, cnt);
    const auto bus = ResolveHipBus(hip_slots_[k], seen, seen_bus, kCanBusCount);
    if (bus < kCanBusCount) {
      hip_bus_known[k] = true;
      hip_known_bus[k] = static_cast<std::uint8_t>(bus);
    }
  }

  std::array<std::uint8_t, control::kRlNumHips> bus_masks{};
  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    if ((candidate_hip_mask & static_cast<std::uint8_t>(1U << k)) == 0U) {
      continue;
    }
    const auto bit = static_cast<std::uint8_t>(1U << k);
    if ((pending_clear_hip_mask_ & bit) != 0U &&
        (drivers::SafeElapsedMs(now_ms, pending_clear_ms_[k]) > 1000U ||
         FloorBusyLocked(now_ms))) {
      pending_clear_hip_mask_ &= static_cast<std::uint8_t>(~bit);
    }
    std::uint8_t raw = drivers::ResolveHipPingBusMask(
        k, hip_bus_known, hip_known_bus, bus_rx_seen, broadcast_unknown_buses,
        kHipAllowedBusMask);
    if ((pending_clear_hip_mask_ & bit) != 0U) {
      raw = static_cast<std::uint8_t>(1U << pending_clear_bus_[k]);
    }
    bus_masks[k] = static_cast<std::uint8_t>(raw & valid_buses);
  }

  const std::uint8_t picked = hip_tx_scheduler_.SelectForTick(bus_masks);
  if (picked == 0U) {
    return 0U;
  }

  const drivers::MitCommand zero_cmd{};
  const drivers::CanPayload zero_payload = drivers::EncodeCommand(zero_cmd, hip_range_);
  std::uint8_t sent = 0U;
  std::uint8_t accepted = 0U;
  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    if ((picked & static_cast<std::uint8_t>(1U << k)) == 0U) {
      continue;
    }
    bool enqueued = true;
    const auto bit = static_cast<std::uint8_t>(1U << k);
    const bool clearing = (pending_clear_hip_mask_ & bit) != 0U;
    const auto& payload = clearing ? drivers::kClearErrorFrame : zero_payload;
    for (std::size_t b = 0; b < kCanBusCount; ++b) {
      if ((bus_masks[k] & static_cast<std::uint8_t>(1U << b)) != 0U) {
        if (!SendStdFrame(can_[b], hip_ids_[k], payload)) {
          ++hip_slots_[k].query_fail_count;
          enqueued = false;
          ++active_tx_fail_count_;
        } else {
          if (!clearing) ++hip_slots_[k].query_enqueue_count;
          hip_tx_scheduler_.RecordIdleEnqueue(b, now_ms);
        }
      }
    }
    if (enqueued) {
      accepted |= bit;
      if (clearing) pending_clear_hip_mask_ &= static_cast<std::uint8_t>(~bit);
      else sent |= bit;
    }
  }
  hip_tx_scheduler_.CommitAccepted(picked, accepted);
  return sent;
}

std::uint8_t ChassisBalanceApp::PickScheduledHipMask(
    std::uint8_t candidate_mask,
    std::array<std::size_t, control::kRlNumHips>& buses_out) {
  const std::size_t fallback_bus = DefaultHipBus();
  std::array<std::uint8_t, control::kRlNumHips> bus_masks{};
  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    if ((candidate_mask & static_cast<std::uint8_t>(1U << k)) == 0U) {
      continue;
    }
    drivers::MitFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t b = 0;
    const bool seen_ok = ReadHipSnapshot(k, fb, ms, b, cnt);
    const std::size_t bus = ResolveHipBus(hip_slots_[k], seen_ok, b, fallback_bus);
    buses_out[k] = bus;
    if (bus < kCanBusCount && can_[bus] != nullptr) {
      bus_masks[k] = static_cast<std::uint8_t>(1U << bus);
    }
  }
  return hip_tx_scheduler_.PickForTick(bus_masks);
}

EnableStepStatus ChassisBalanceApp::StepPacedEnable() {
  if (StopRequestedLocked()) {
    enable_hip_mask_ = 0U;
    return EnableStepStatus::kStopped;
  }
  if ((enable_hip_mask_ & 0x0FU) == 0U) {
    return EnableStepStatus::kOk;
  }

  std::array<std::size_t, control::kRlNumHips> target_bus{
      kCanBusCount, kCanBusCount, kCanBusCount, kCanBusCount};
  std::array<std::uint8_t, control::kRlNumHips> bus_masks{};
  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    if ((enable_hip_mask_ & static_cast<std::uint8_t>(1U << k)) == 0U) {
      continue;
    }
    drivers::MitFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t b = 0;
    const bool seen = ReadHipSnapshot(k, fb, ms, b, cnt);
    std::size_t exact_bus = ResolveHipBus(hip_slots_[k], seen, b, kCanBusCount);
    if (exact_bus >= kCanBusCount || can_[exact_bus] == nullptr) {
      ++active_tx_fail_count_;
      return EnableStepStatus::kTxFailed;
    }
    target_bus[k] = exact_bus;
    bus_masks[k] = static_cast<std::uint8_t>(1U << exact_bus);
  }

  const std::uint8_t picked = hip_tx_scheduler_.PickForTick(bus_masks);
  if (picked == 0U) {
    ++active_tx_fail_count_;
    return EnableStepStatus::kTxFailed;
  }
  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    if ((picked & static_cast<std::uint8_t>(1U << k)) == 0U) {
      continue;
    }
    if (StopRequestedLocked()) {
      return EnableStepStatus::kStopped;
    }
    if (target_bus[k] >= kCanBusCount || can_[target_bus[k]] == nullptr ||
        !SendStdFrame(can_[target_bus[k]], hip_ids_[k], drivers::kEnableFrame)) {
      ++active_tx_fail_count_;
      return EnableStepStatus::kTxFailed;
    }
    enabled_hip_mask_ =
        static_cast<std::uint8_t>(enabled_hip_mask_ | static_cast<std::uint8_t>(1U << k));
    enabled_hip_buses_[k] = static_cast<std::uint8_t>(target_bus[k]);
    enable_hip_mask_ =
        static_cast<std::uint8_t>(enable_hip_mask_ & static_cast<std::uint8_t>(~static_cast<std::uint8_t>(1U << k)));
    drivers::MitFeedback post_fb{};
    std::uint32_t post_ms = 0, post_cnt = 0;
    std::uint8_t post_bus = 0xFFU;
    const bool post_seen = ReadHipSnapshot(k, post_fb, post_ms, post_bus, post_cnt);
    const std::uint8_t exp_bus = static_cast<std::uint8_t>(target_bus[k]);
    const bool baseline_ok =
        post_seen && (target_bus[k] < drivers::kHipSchedulerMaxBuses) && (post_bus == exp_bus);
    warmup_fb_gate_.OnHipEnabled(k, exp_bus, baseline_ok, post_cnt);
    if (!baseline_ok) {
      return EnableStepStatus::kFeedbackMissing;
    }
  }
  return EnableStepStatus::kOk;
}

EnableStepStatus ChassisBalanceApp::StepPacedWarmupQuery() {
  if (StopRequestedLocked()) {
    return EnableStepStatus::kStopped;
  }
  std::array<std::size_t, control::kRlNumHips> target_bus{
      kCanBusCount, kCanBusCount, kCanBusCount, kCanBusCount};
  std::array<std::uint8_t, control::kRlNumHips> bus_masks{};
  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    drivers::MitFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t b = 0;
    const bool seen = ReadHipSnapshot(k, fb, ms, b, cnt);
    std::size_t exact_bus = ResolveHipBus(hip_slots_[k], seen, b, kCanBusCount);
    if (exact_bus >= kCanBusCount &&
        (enabled_hip_mask_ & static_cast<std::uint8_t>(1U << k)) != 0U &&
        enabled_hip_buses_[k] < kCanBusCount) {
      exact_bus = enabled_hip_buses_[k];
    }
    if (exact_bus >= kCanBusCount || can_[exact_bus] == nullptr) {
      ++active_tx_fail_count_;
      return EnableStepStatus::kTxFailed;
    }
    target_bus[k] = exact_bus;
    bus_masks[k] = static_cast<std::uint8_t>(1U << exact_bus);
  }

  const std::uint8_t picked = hip_tx_scheduler_.PickForTick(bus_masks);
  if (picked == 0U) {
    ++active_tx_fail_count_;
    return EnableStepStatus::kTxFailed;
  }

  const drivers::MitCommand zero_cmd{};
  const drivers::CanPayload zero_payload = drivers::EncodeCommand(zero_cmd, hip_range_);
  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    if ((picked & static_cast<std::uint8_t>(1U << k)) == 0U) {
      continue;
    }
    if (StopRequestedLocked()) {
      return EnableStepStatus::kStopped;
    }
    if (target_bus[k] >= kCanBusCount || can_[target_bus[k]] == nullptr ||
        !SendStdFrame(can_[target_bus[k]], hip_ids_[k], zero_payload)) {
      ++hip_slots_[k].query_fail_count;
      ++active_tx_fail_count_;
      return EnableStepStatus::kTxFailed;
    }
    ++hip_slots_[k].query_enqueue_count;
  }
  return EnableStepStatus::kOk;
}

WheelZeroStatus ChassisBalanceApp::SendZeroWheelCurrents(bool send_fallback_if_unseen,
                                                         bool require_all_wheels) {
  if (!send_fallback_if_unseen && StopRequestedLocked()) {
    return WheelZeroStatus::kStopped;
  }
  const drivers::CanPayload zero_dji = drivers::EncodeDjiCurrentFrame({0, 0, 0, 0});
  std::array<bool, kCanBusCount> bus_needed{false, false, false};
  bool any = false;
  for (std::size_t w = 0; w < control::kRlNumWheels; ++w) {
    drivers::DjiFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t b = 0;
    if (!ReadWheelSnapshot(w, fb, ms, b, cnt) || b >= kCanBusCount) {
      if (require_all_wheels) {
        return WheelZeroStatus::kMissingRoute;
      }
      continue;
    }
    if (can_[b] == nullptr) {
      if (require_all_wheels) {
        ++active_tx_fail_count_;
        return WheelZeroStatus::kTxFailed;
      }
      continue;
    }
    bus_needed[b] = true;
    any = true;
  }
  if (!any) {
    if (send_fallback_if_unseen) {
      const std::size_t fb_bus = DefaultWheelBus();
      if (fb_bus < kCanBusCount && can_[fb_bus] != nullptr) {
        return SendStdFrame(can_[fb_bus], drivers::kDjiGroup1TxId, zero_dji)
                   ? WheelZeroStatus::kOk
                   : WheelZeroStatus::kTxFailed;
      }
      return WheelZeroStatus::kTxFailed;
    }
    return WheelZeroStatus::kMissingRoute;
  }
  for (std::size_t b = 0; b < kCanBusCount; ++b) {
    if (!bus_needed[b]) {
      continue;
    }
    if (!send_fallback_if_unseen && StopRequestedLocked()) {
      return WheelZeroStatus::kStopped;
    }
    if (!SendStdFrame(can_[b], drivers::kDjiGroup1TxId, zero_dji)) {
      if (!send_fallback_if_unseen) {
        ++active_tx_fail_count_;
      }
      return WheelZeroStatus::kTxFailed;
    }
    if (motors_hw_enabled_) {
      active_wheel_bus_mask_ =
          static_cast<std::uint8_t>(active_wheel_bus_mask_ | static_cast<std::uint8_t>(1U << b));
    }
  }
  return WheelZeroStatus::kOk;
}

void ChassisBalanceApp::StartPacedDisable() {
  bool already_disabled = !motors_hw_enabled_ && enabled_hip_mask_ == 0U &&
      enable_hip_mask_ == 0U && warmup_ticks_remaining_ == 0U &&
      active_wheel_bus_mask_ == 0U && !disable_tracker_.Active() &&
      !disable_tracker_.StopIncomplete();
  const auto now_ms = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  diagnostic_poll_until_ms_ = 0U;
  pending_clear_hip_mask_ = 0U;
  warmup_ticks_remaining_ = 0U;
  warmup_fb_gate_.Reset();
  enable_hip_mask_ = 0U;
  motors_hw_enabled_ = false;
  pending_ping_mask_ = 0U;
  pending_ping_broadcast_ = false;

  std::array<std::uint8_t, drivers::kHipSchedulerMaxHips> exact_hip_bus_masks{0U, 0U, 0U, 0U};

  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    drivers::MitFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t b = 0;
    const bool seen = ReadHipSnapshot(k, fb, ms, b, cnt);
    already_disabled = already_disabled && seen && fb.state == 0U &&
        drivers::SafeElapsedMs(now_ms, ms) <= kMotorTimeoutMs;
    if (seen && b < kCanBusCount) {
      exact_hip_bus_masks[k] = static_cast<std::uint8_t>(
          exact_hip_bus_masks[k] | static_cast<std::uint8_t>(1U << b));
    }
    if (hip_slots_[k].bus_known.load(std::memory_order_acquire)) {
      const std::uint8_t kb = hip_slots_[k].known_bus.load(std::memory_order_relaxed);
      if (kb < kCanBusCount) {
        exact_hip_bus_masks[k] = static_cast<std::uint8_t>(
            exact_hip_bus_masks[k] | static_cast<std::uint8_t>(1U << kb));
      }
    }
    if ((enabled_hip_mask_ & static_cast<std::uint8_t>(1U << k)) != 0U &&
        enabled_hip_buses_[k] < kCanBusCount) {
      exact_hip_bus_masks[k] = static_cast<std::uint8_t>(
          exact_hip_bus_masks[k] | static_cast<std::uint8_t>(1U << enabled_hip_buses_[k]));
    }
  }

  // Repeated stop requests need no mode frames when fresh feedback confirms
  // every hip disabled and this application has no outstanding actuator output.
  if (already_disabled) return;

  std::uint8_t wheel_bus_mask = static_cast<std::uint8_t>(active_wheel_bus_mask_ & 0x07U);
  for (std::size_t w = 0; w < control::kRlNumWheels; ++w) {
    drivers::DjiFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t b = 0;
    if (ReadWheelSnapshot(w, fb, ms, b, cnt) && b < kCanBusCount) {
      wheel_bus_mask = static_cast<std::uint8_t>(wheel_bus_mask | static_cast<std::uint8_t>(1U << b));
    }
  }

  const drivers::CanPayload zero_dji = drivers::EncodeDjiCurrentFrame({0, 0, 0, 0});
  auto send_hip = [this](std::size_t k, std::uint8_t bus) -> bool {
    return bus < kCanBusCount && SendStdFrame(can_[bus], hip_ids_[k], drivers::kDisableFrame);
  };
  auto send_wheel = [this, &zero_dji](std::size_t bus) -> bool {
    if (bus != kWheelDedicatedBus || can_[bus] == nullptr) return false;
    const bool ok1 = SendStdFrame(can_[bus], drivers::kDjiGroup1TxId, zero_dji);
    const bool ok2 = SendStdFrame(can_[bus], drivers::kDjiGroup2TxId, zero_dji);
    return ok1 && ok2;
  };

  const auto start_us = static_cast<std::uint32_t>(LibXR::Timebase::GetMicroseconds());
  disable_tracker_.BeginAt(start_us, exact_hip_bus_masks, wheel_bus_mask, send_hip, send_wheel);
  enabled_hip_mask_ = 0U;
  enabled_hip_buses_.fill(drivers::DisableRetryTracker::kUnknownBus);
  active_wheel_bus_mask_ = 0U;
}

ActiveTxStatus ChassisBalanceApp::SendActiveControl(const control::RlChassisOutput& out) {
  if (StopRequestedLocked()) {
    return ActiveTxStatus::kStopped;
  }
  // 1) 4 路小米铁蛋关节电机 MIT 标准帧（仅按精确已知总线调度发送）
  std::array<std::size_t, control::kRlNumHips> hip_buses{
      kCanBusCount, kCanBusCount, kCanBusCount, kCanBusCount};
  std::array<std::uint8_t, control::kRlNumHips> hip_bus_masks{};
  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    drivers::MitFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t b = 0;
    const bool seen = ReadHipSnapshot(k, fb, ms, b, cnt);
    std::size_t exact_bus = ResolveHipBus(hip_slots_[k], seen, b, kCanBusCount);
    if (exact_bus >= kCanBusCount &&
        (enabled_hip_mask_ & static_cast<std::uint8_t>(1U << k)) != 0U &&
        enabled_hip_buses_[k] < kCanBusCount) {
      exact_bus = enabled_hip_buses_[k];
    }
    if (exact_bus >= kCanBusCount || can_[exact_bus] == nullptr) {
      ++active_tx_fail_count_;
      return ActiveTxStatus::kHipTxFailed;
    }
    hip_buses[k] = exact_bus;
    hip_bus_masks[k] = static_cast<std::uint8_t>(1U << exact_bus);
  }

  const std::uint8_t picked_hips = hip_tx_scheduler_.PickForTick(hip_bus_masks);
  if (picked_hips == 0U) {
    ++active_tx_fail_count_;
    return ActiveTxStatus::kHipTxFailed;
  }

  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    if ((picked_hips & static_cast<std::uint8_t>(1U << k)) == 0U) {
      continue;
    }
    if (StopRequestedLocked()) {
      return ActiveTxStatus::kStopped;
    }
    drivers::MitCommand cmd{};
    const float sgn = hip_signs_[k] >= 0.0f ? 1.0f : -1.0f;
    const bool use_pure_torque =
        out.force_pure_torque || (mit_exec_mode_ == MitExecMode::kPureTorque);
    if (!use_pure_torque) {
      cmd.position = hip_zero_offsets_[k] + sgn * out.q_hip_target[k];
      cmd.velocity = 0.0f;
      cmd.kp = out.hip_kp;
      cmd.kd = out.hip_kd;
      cmd.torque = sgn * out.tau_hip_ff[k];
    } else {
      cmd.position = 0.0f;
      cmd.velocity = 0.0f;
      cmd.kp = 0.0f;
      cmd.kd = 0.0f;
      cmd.torque = sgn * out.tau_hip[k];
    }
    const drivers::CanPayload payload = drivers::EncodeCommand(cmd, hip_range_);
    if (!SendStdFrame(can_[hip_buses[k]], hip_ids_[k], payload)) {
      ++active_tx_fail_count_;
      return ActiveTxStatus::kHipTxFailed;
    }
    sent_hips_ |= static_cast<std::uint8_t>(1U << k);
  }

  // 2) 2 路 DJI M3508 驱动轮 0x200 标准帧（仅按精确已知总线发送）
  std::array<std::array<std::int16_t, 4>, kCanBusCount> bus_currents{};
  std::array<bool, kCanBusCount> bus_used{false, false, false};

  for (std::size_t w = 0; w < control::kRlNumWheels; ++w) {
    const std::uint8_t esc_id = wheel_esc_ids_[w];
    if (esc_id < 1U || esc_id > 4U) {
      ++active_tx_fail_count_;
      return ActiveTxStatus::kWheelTxFailed;
    }
    const float sgn = wheel_signs_[w] >= 0.0f ? 1.0f : -1.0f;
    const std::int16_t cur = drivers::WheelTorqueToC620Current(sgn * out.tau_wheel[w]);

    drivers::DjiFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t b = 0;
    if (!ReadWheelSnapshot(w, fb, ms, b, cnt) || b >= kCanBusCount || can_[b] == nullptr) {
      ++active_tx_fail_count_;
      return ActiveTxStatus::kWheelTxFailed;
    }
    bus_currents[b][esc_id - 1U] = cur;
    bus_used[b] = true;
  }

  for (std::size_t b = 0; b < kCanBusCount; ++b) {
    if (bus_used[b]) {
      if (StopRequestedLocked()) {
        return ActiveTxStatus::kStopped;
      }
      if (!SendStdFrame(can_[b], drivers::kDjiGroup1TxId,
                        drivers::EncodeDjiCurrentFrame(bus_currents[b]))) {
        ++active_tx_fail_count_;
        return ActiveTxStatus::kWheelTxFailed;
      }
      active_wheel_bus_mask_ =
          static_cast<std::uint8_t>(active_wheel_bus_mask_ | static_cast<std::uint8_t>(1U << b));
    }
  }
  return ActiveTxStatus::kOk;
}

void ChassisBalanceApp::TaskEntry(void* arg) {
  static_cast<ChassisBalanceApp*>(arg)->TaskLoop();
}

control::RlFault ChassisBalanceApp::StartFaultLocked(std::uint32_t now_ms) const {
  if (floor_estop_.load(std::memory_order_acquire)) return control::RlFault::kEmergencyStop;
  if (rejected_hips_.load(std::memory_order_acquire)) return control::RlFault::kHipFrameRejected;
  if (start_check_ != control::RlFault::kNone) return start_check_;
  return start_window_.Ready(now_ms, config_version_) ? control::RlFault::kNone
                                                     : control::RlFault::kStartFeedback;
}

void ChassisBalanceApp::TaskLoop() {
  if (AcquireSpi2(200)) {
    if (InitBmi088Hardware()) {
      CalibrateBmi088GyroAndLevel(200);
    }
    ReleaseSpi2(false);
  }

  imu_calibrating_.store(false);
  TickType_t last_wake = xTaskGetTickCount();
  std::uint32_t hz_window_start_ms = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  std::uint32_t hz_window_ticks = 0;
  std::uint32_t measured_hz = 0;
  std::uint32_t total_ticks = 0, previous_us = 0;
  bool missed_lock = false;

  while (true) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kControlPeriodMs));
    const std::uint32_t now_ms = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());

    const auto now_us = static_cast<std::uint32_t>(LibXR::Timebase::GetMicroseconds());
    const auto period_us = now_us - previous_us;
    previous_us = now_us;
    // 处理 CLI 请求的 IMU 重初始化或零偏重校准（仅在未解锁态）
    if (!armed_.load(std::memory_order_acquire) && (imu_reinit_req_ || imu_recal_req_)) {
      imu_calibrating_.store(true);
      if (imu_reinit_req_.exchange(false, std::memory_order_acq_rel)) {
        if (AcquireSpi2(50)) {
          InitBmi088Hardware();
          ReleaseSpi2(false);
        }
        last_wake = xTaskGetTickCount();
      }
      if (imu_recal_req_.exchange(false, std::memory_order_acq_rel)) {
        bool cal_ok = false;
        if (AcquireSpi2(50)) {
          if (!imu_state_.init_ok) InitBmi088Hardware();
          cal_ok = CalibrateBmi088GyroAndLevel(200);
          ReleaseSpi2(false);
        }
        if (async_imu_ack_waiting_.exchange(false, std::memory_order_acq_rel)) {
          const auto clamp_i16 = [](float val) -> std::int16_t {
            if (!std::isfinite(val)) return 0;
            const long r = std::lround(val);
            return static_cast<std::int16_t>(r < -32767L ? -32767L : (r > 32767L ? 32767L : r));
          };
          const std::uint8_t st =
              !imu_state_.init_ok
                  ? static_cast<std::uint8_t>(DS5_ACK_ERR_SENSOR_OFFLINE)
                  : (cal_ok ? static_cast<std::uint8_t>(DS5_ACK_OK)
                            : static_cast<std::uint8_t>(DS5_ACK_ERR_NOT_STATIONARY));
          async_imu_ack_bytes_ = ds5_remote::Receiver::EncodeAck(
              async_imu_seq_, async_imu_cmd_id_, st,
              {clamp_i16(imu_state_.acc_body[0] * 100.0f),
               clamp_i16(imu_state_.acc_body[1] * 100.0f),
               clamp_i16(imu_state_.acc_body[2] * 100.0f),
               static_cast<std::int16_t>(cal_ok ? 1 : 0)});
          async_imu_ack_ready_.store(true, std::memory_order_release);
        }
        last_wake = xTaskGetTickCount();
      }
      imu_calibrating_.store(false);
    }

    // 1) 500 Hz 板载 BMI088 SPI2 采样 + Mahony 姿态更新（若 selftest 短暂占用 SPI2 则跳过本拍）
    if (xSemaphoreTake(spi_mutex_, 0) == pdTRUE) {
      PollBmi088Step(kControlDt, now_ms);
      xSemaphoreGive(spi_mutex_);
    }
    imu_state_.online = imu_state_.init_ok &&
                        (drivers::SafeElapsedMs(now_ms, imu_state_.last_update_ms) <= kImuTimeoutMs);

    // 2) 读取四髋与双轮无锁快照并检查超时
    control::RlChassisState state{};
    state.gyro_body = imu_state_.gyro_body;
    state.up_in_body = imu_state_.up_in_body;
    state.imu_online = imu_state_.online;

    std::array<std::uint32_t, control::kRlNumHips> tick_hip_rx_counts{};
    std::array<std::uint8_t, 4> tick_hip_buses{0xFFU, 0xFFU, 0xFFU, 0xFFU};
    std::array<bool, control::kRlNumHips> tick_hip_valid{};
    std::array<std::uint8_t, 7> ages{};
    ages.fill(255);
    const auto age = [now_ms](std::uint32_t stamp) {
      return static_cast<std::uint8_t>(std::min<std::uint32_t>(255U, drivers::SafeElapsedMs(now_ms, stamp)));
    };
    ages[6] = age(imu_state_.last_update_ms);
    std::array<float, 4> measured_hip{};
    std::array<std::int16_t, 2> wheel_current{};
    bool all_disabled = true;
    bool all_hips_fresh = true;
    for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
      drivers::MitFeedback fb{};
      std::uint32_t last_ms = 0, cnt = 0;
      std::uint8_t bus = 0;
      if (ReadHipSnapshot(k, fb, last_ms, bus, cnt)) {
        const float sgn = hip_signs_[k] >= 0.0f ? 1.0f : -1.0f;
        ages[k] = age(last_ms);
        all_disabled &= fb.state == 0U;
        measured_hip[k] = sgn * fb.torque;
        state.q_hip[k] = fb.position;  // apply mutable offsets under ctrl_mutex_
        state.dq_hip[k] = sgn * fb.velocity;
        const bool hip_valid =
            (drivers::SafeElapsedMs(now_ms, last_ms) <= kMotorTimeoutMs) && (fb.state < 8U);
        tick_hip_rx_counts[k] = cnt;
        tick_hip_buses[k] = bus;
        tick_hip_valid[k] = hip_valid;
        if (!hip_valid) {
          all_hips_fresh = false;
        }
      } else {
        all_hips_fresh = false;
      }
    }
    state.hips_online = all_hips_fresh;

    bool all_wheels_fresh = true;
    for (std::size_t w = 0; w < control::kRlNumWheels; ++w) {
      drivers::DjiFeedback fb{};
      std::uint32_t last_ms = 0, cnt = 0;
      std::uint8_t bus = 0;
      if (ReadWheelSnapshot(w, fb, last_ms, bus, cnt)) {
        const float sgn = wheel_signs_[w] >= 0.0f ? 1.0f : -1.0f;
        ages[4 + w] = age(last_ms);
        wheel_current[w] = fb.raw_current;
        state.dq_wheel[w] =
            sgn * drivers::WheelRadPerSecFromRpm(fb.rpm, wheel_gear_ratio_);
        if (drivers::SafeElapsedMs(now_ms, last_ms) > kMotorTimeoutMs || fb.temperature_c > 80U) {
          all_wheels_fresh = false;
        }
      } else {
        all_wheels_fresh = false;
      }
    }
    state.wheels_online = all_wheels_fresh;

    // 3) 汇总遥控 / 台架定时运行指令
    control::RlChassisCommand user_cmd{};

    if (xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(1)) == pdTRUE) {
      const bool discontinuity = missed_lock || period_us > 6000U;
      missed_lock = false;
      const auto rejected = static_cast<std::uint8_t>(rejected_hips_.exchange(0));
      sent_hips_ = 0;
      const bool powered = motors_hw_enabled_;
      const bool in_control = powered && warmup_ticks_remaining_ == 0U;
      ApplyFeedbackAges(state, ages, in_control);
      for (unsigned k = 0; k < 4; ++k) {
        if (tick_hip_buses[k] != 0xFFU)
          state.q_hip[k] = hip_signs_[k] * (state.q_hip[k] - hip_zero_offsets_[k]);
      }
      start_check_ = controller_.ValidateStart(state);
      if (rejected) start_check_ = control::RlFault::kHipFrameRejected;
      if (start_check_ == control::RlFault::kNone && !controller_.Quiet(state))
        start_check_ = control::RlFault::kStartMotion;
      start_window_.Observe(now_ms, config_version_, tick_hip_rx_counts, tick_hip_buses,
                            state.q_hip, !powered && !discontinuity && all_disabled &&
                            !external_can_owner_.load() && !floor_active_ && !disable_tracker_.Active() &&
                            start_check_ == control::RlFault::kNone);
      const std::uint32_t bseq = ping_bcast_seq_.load(std::memory_order_acquire);
      const std::uint32_t pseq = ping_req_seq_.load(std::memory_order_acquire);
      if (bseq != last_ping_bcast_seq_) {
        last_ping_bcast_seq_ = bseq;
        pending_ping_mask_ = 0x0FU;
        pending_ping_broadcast_ = true;
      }
      if (pseq != last_ping_req_seq_) {
        last_ping_req_seq_ = pseq;
        pending_ping_mask_ = 0x0FU;
      }
      if (disarm_cleanup_req_.exchange(false, std::memory_order_seq_cst)) {
        const std::uint32_t cleanup_gen = stop_gen_.Capture();
        armed_.store(false, std::memory_order_seq_cst);
        pending_hip_zero_capture_.store(false, std::memory_order_seq_cst);
        pending_timed_run_.store(false, std::memory_order_seq_cst);
        bench_override_active_ = false;
        deadman_gate_.Latch(CurrentCmdSeq(now_ms), true);
        controller_.Reset();
        StartPacedDisable();
        if (!stop_gen_.Matches(cleanup_gen)) {
          disarm_cleanup_req_.store(true, std::memory_order_seq_cst);
        }
      }

      if (floor_active_) StepFloorLocked(now_ms);
      const ds5_remote::RemoteState remote =
          remote_fn_ ? remote_fn_(remote_ctx_, now_ms) : ds5_remote::RemoteState{};
      latest_cmd_seq_ = remote.cmd_frame_count;
      const bool remote_enabled = deadman_gate_.Evaluate(
          remote.online, remote.bt_connected, remote.enabled, remote.cmd_frame_count);
      // L1 enters the existing RL startup directly. App arming is optional.
      if (remote_enabled && !armed_.load(std::memory_order_seq_cst) &&
          !floor_estop_.load(std::memory_order_acquire) &&
          !imu_calibrating_ && !imu_reinit_req_ && !imu_recal_req_ &&
          !async_imu_ack_waiting_ &&
          !IsBusyForConfigMutationLocked()) {
        active_run_gen_ = stop_gen_.Capture();
        controller_.Reset();
        armed_.store(true, std::memory_order_seq_cst);
      }
      const auto recovery_mask = mc02_fdcan_recovery_pending_mask();
      if (recovery_mask != 0U) {
        const bool was_active = armed_.load(std::memory_order_seq_cst) ||
                                motors_hw_enabled_ || enabled_hip_mask_ != 0U ||
                                active_wheel_bus_mask_ != 0U;
        armed_.store(false, std::memory_order_seq_cst);
        bench_override_active_ = false;
        last_fault_ = control::RlFault::kCanTxFailed;
        deadman_gate_.Latch(latest_cmd_seq_, true);
        controller_.ForceFault(control::RlFault::kCanTxFailed);
        start_window_.Reset();
        if (was_active && !disable_tracker_.Active()) {
          StartPacedDisable();
        }
        for (std::size_t b = 0; b < kCanBusCount; ++b) {
          if ((recovery_mask & static_cast<std::uint32_t>(1U << b)) != 0U) {
            mc02_fdcan_recover_bus(static_cast<std::uint32_t>(b));
          }
        }
      }

      bool is_armed = !StopRequestedLocked();
      if (is_armed) {
        if (bench_override_active_) {
          if (static_cast<std::int32_t>(bench_end_ms_ - now_ms) > 0) {
            user_cmd = bench_cmd_;
            user_cmd.enabled = true;
          } else {
            bench_override_active_ = false;
            deadman_gate_.Latch(latest_cmd_seq_, true);
            armed_.store(false, std::memory_order_seq_cst);
            is_armed = false;
            user_cmd.enabled = false;
          }
        } else if (remote_fn_ != nullptr) {
          const ds5_remote::RemoteState& rc = remote;
          user_cmd.enabled = remote_enabled;
          if (user_cmd.enabled) {
            user_cmd.vx = rc.ly * teleop_max_vx_;
            user_cmd.wz = -rc.rx * teleop_max_wz_;
            user_cmd.dz = (rc.r2 - rc.l2) * teleop_max_dz_;
          }
        }
      }

      const auto step_pending_ping = [&]() {
        const std::uint8_t sent = StepPacedHipPing(pending_ping_mask_, pending_ping_broadcast_);
        if (sent == 0U) {
          return;
        }
        pending_ping_mask_ =
            static_cast<std::uint8_t>(pending_ping_mask_ & static_cast<std::uint8_t>(~sent));
        if (pending_ping_mask_ == 0U) {
          pending_ping_broadcast_ = false;
        }
      };

      const bool capture = user_cmd.enabled || powered;
      control::RlChassisOutput ctrl_out{};
      if (disable_tracker_.Active()) {
        // 最高优先级：分拍完成全部失能帧发送，期间保持算法零力矩并维持故障锁存语义
        const drivers::CanPayload zero_dji = drivers::EncodeDjiCurrentFrame({0, 0, 0, 0});
        auto send_hip = [this](std::size_t k, std::uint8_t bus) -> bool {
          return bus < kCanBusCount && SendStdFrame(can_[bus], hip_ids_[k], drivers::kDisableFrame);
        };
        auto send_wheel = [this, &zero_dji](std::size_t bus) -> bool {
          if (bus != kWheelDedicatedBus || can_[bus] == nullptr) return false;
          const bool ok1 = SendStdFrame(can_[bus], drivers::kDjiGroup1TxId, zero_dji);
          const bool ok2 = SendStdFrame(can_[bus], drivers::kDjiGroup2TxId, zero_dji);
          return ok1 && ok2;
        };
        // Sample before submitting wheel zero, which would itself make TX busy.
        std::uint8_t idle = 0;
        for (std::size_t b = 0; b < kCanBusCount; ++b) {
          if (can_[b] && mc02_fdcan_tx_idle(b)) idle |= 1U << b;
        }
        const auto send_us = static_cast<std::uint32_t>(LibXR::Timebase::GetMicroseconds());
        disable_tracker_.StepAt(send_us, idle, send_hip, send_wheel);
        if (disable_tracker_.StopIncomplete()) {
          if (last_fault_ == control::RlFault::kNone) last_fault_ = control::RlFault::kCanTxFailed;
          deadman_gate_.Latch(latest_cmd_seq_, true);
        }
        if (is_armed && controller_.Mode() == control::RlMode::kFault) {
          deadman_gate_.Latch(latest_cmd_seq_, true);
          ctrl_out = controller_.Step(state, user_cmd, nullptr, nullptr);
        } else {
          control::RlChassisCommand dis_cmd{};
          ctrl_out = controller_.Step(state, dis_cmd, nullptr, nullptr);
        }
      } else if (!is_armed) {
        // Poll real position feedback while idle, independently of Apps and arming.
        if (motors_hw_enabled_ || enabled_hip_mask_ != 0U || active_wheel_bus_mask_ != 0U) {
          StartPacedDisable();
        } else if (pending_ping_mask_ != 0U) {
          step_pending_ping();
        } else if (!disable_tracker_.StopIncomplete()) {
          StepPacedHipPing(0x0FU, false);
          ++idle_ping_div_;
        }
        control::RlChassisCommand dis_cmd{};
        ctrl_out = controller_.Step(state, dis_cmd, nullptr, nullptr);
        warmup_ticks_remaining_ = 0U;
        enable_hip_mask_ = 0U;
      } else if (!user_cmd.enabled) {
        // 已解锁但未按使能死区键：若刚从使能退出则启动分拍失能，并以分拍零增益轮询保持关节位置新鲜
        if (motors_hw_enabled_ || enabled_hip_mask_ != 0U || active_wheel_bus_mask_ != 0U) {
          StartPacedDisable();
        } else if (pending_ping_mask_ != 0U) {
          step_pending_ping();
        } else if (!disable_tracker_.StopIncomplete()) {
          StepPacedHipPing(0x0FU, false);
          if ((idle_ping_div_ % kStandbyWheelZeroDivider) == 0U) {
            SendZeroWheelCurrents(false);
          }
          ++idle_ping_div_;
        }
        warmup_ticks_remaining_ = 0U;
        enable_hip_mask_ = 0U;
        ctrl_out = controller_.Step(state, user_cmd, nullptr, nullptr);
        armed_.store(false, std::memory_order_seq_cst);
      } else if (controller_.Mode() == control::RlMode::kFault) {
        // 故障锁存态：必须等使能键松开才能清故障，严禁按住 L1 自动重发 0xFC
        if (controller_.Fault() != control::RlFault::kNone) {
          last_fault_ = controller_.Fault();
        }
        deadman_gate_.Latch(latest_cmd_seq_, true);
        if (motors_hw_enabled_ || enabled_hip_mask_ != 0U || active_wheel_bus_mask_ != 0U) {
          StartPacedDisable();
        }
        warmup_ticks_remaining_ = 0U;
        enable_hip_mask_ = 0U;
        ctrl_out = controller_.Step(state, user_cmd, nullptr, nullptr);
      } else {
        // 未使能 / 32ms 预热 / SoftStart-Blend 全程执行 start_min_up_z，进入 Active 后执行 run_min_up_z
        const bool strict_tilt =
            (!motors_hw_enabled_) || (warmup_ticks_remaining_ > 0U) ||
            (controller_.Mode() != control::RlMode::kActive);
        auto pre_fault = controller_.ValidateState(state, strict_tilt);
        if (pre_fault == control::RlFault::kNone) {
          if (!powered) pre_fault = StartFaultLocked(now_ms);
          else if (controller_.Mode() == control::RlMode::kDisabled) pre_fault = start_check_;
        }
        if (rejected) pre_fault = control::RlFault::kHipFrameRejected;
        if (discontinuity) pre_fault = control::RlFault::kControlGap;
        const auto abort_fault = [&](control::RlFault fault, bool count_tx_fail) {
          if (count_tx_fail) {
            ++active_tx_fail_count_;
          }
          last_fault_ = fault;
          controller_.ForceFault(fault);
          deadman_gate_.Latch(latest_cmd_seq_, true);
          if (motors_hw_enabled_ || enabled_hip_mask_ || active_wheel_bus_mask_) StartPacedDisable();
          start_window_.Reset();
          ctrl_out = control::RlChassisOutput{};
          ctrl_out.mode = control::RlMode::kFault;
          ctrl_out.fault = fault;
          bench_override_active_ = false;
          armed_.store(false, std::memory_order_seq_cst);
        };

        if (disable_tracker_.StopIncomplete() || pre_fault != control::RlFault::kNone) {
          abort_fault(pre_fault != control::RlFault::kNone ? pre_fault : control::RlFault::kCanTxFailed,
                      false);
        } else {
          if (!motors_hw_enabled_) {
            last_fault_ = control::RlFault::kNone;
            start_window_.Reset();
            motors_hw_enabled_ = true;
            warmup_fb_gate_.Reset();
            enabled_hip_mask_ = 0U;
            enable_hip_mask_ = 0x0FU;
            warmup_ticks_remaining_ = kHipEnableWarmupTicks;
            pending_ping_mask_ = 0U;
            pending_ping_broadcast_ = false;
          } else {
            for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
              warmup_fb_gate_.ObserveHipFeedback(k, tick_hip_valid[k], tick_hip_buses[k],
                                                 tick_hip_rx_counts[k]);
            }
          }

          if (warmup_ticks_remaining_ > 0U) {
            --warmup_ticks_remaining_;
            const WheelZeroStatus wz_st = SendZeroWheelCurrents(false, true);
            if (wz_st == WheelZeroStatus::kStopped) {
              StartPacedDisable();
              ctrl_out = control::RlChassisOutput{};
            } else if (wz_st == WheelZeroStatus::kMissingRoute) {
              abort_fault(control::RlFault::kWheelTimeout, false);
            } else if (wz_st == WheelZeroStatus::kTxFailed) {
              abort_fault(control::RlFault::kCanTxFailed, false);
            } else {
              const EnableStepStatus est =
                  (enable_hip_mask_ != 0U) ? StepPacedEnable() : StepPacedWarmupQuery();
              if (est == EnableStepStatus::kStopped) {
                StartPacedDisable();
                ctrl_out = control::RlChassisOutput{};
              } else if (est == EnableStepStatus::kTxFailed) {
                abort_fault(control::RlFault::kCanTxFailed, false);
              } else if (est == EnableStepStatus::kFeedbackMissing) {
                abort_fault(control::RlFault::kHipTimeout, false);
              } else {
                control::RlChassisCommand hold_dis{};
                ctrl_out = controller_.Step(state, hold_dis, nullptr, nullptr);
              }
            }
          } else if ((enabled_hip_mask_ & 0x0FU) != 0x0FU || enable_hip_mask_ != 0U) {
            abort_fault(control::RlFault::kCanTxFailed, true);
          } else if (!warmup_fb_gate_.AllHipsConfirmed()) {
            abort_fault(control::RlFault::kHipTimeout, false);
          } else {
            RlPolicyRunner::CallbackBinding binding{&policy_runner_,
                                                    controller_.Params().model_kind};
            ctrl_out =
                controller_.Step(state, user_cmd, &RlPolicyRunner::InferCallback, &binding);
            if (ctrl_out.mode == control::RlMode::kFault) {
              abort_fault(ctrl_out.fault, false);
            } else if (ctrl_out.mode == control::RlMode::kDisabled) {
              abort_fault(control::RlFault::kStartFeedback, false);
            } else if (rejected_hips_.load(std::memory_order_acquire)) {
              abort_fault(control::RlFault::kHipFrameRejected, false);
            } else {
              const ActiveTxStatus tx_st = SendActiveControl(ctrl_out);
              if (tx_st == ActiveTxStatus::kStopped) {
                StartPacedDisable();
                ctrl_out = control::RlChassisOutput{};
              } else if (tx_st != ActiveTxStatus::kOk) {
                abort_fault(control::RlFault::kCanTxFailed, false);
              }
            }
          }
        }
      }

      ++total_ticks;
      ++hz_window_ticks;
      const std::uint32_t elapsed_window = drivers::SafeElapsedMs(now_ms, hz_window_start_ms);
      if (elapsed_window == drivers::kStaleElapsedMs) {
        hz_window_ticks = 0;
        hz_window_start_ms = now_ms;
      } else if (elapsed_window >= 1000U) {
        measured_hz = (hz_window_ticks * 1000U) / elapsed_window;
        hz_window_ticks = 0;
        hz_window_start_ms = now_ms;
      }

      telemetry_.imu = imu_state_;
      telemetry_.state = state;
      telemetry_.cmd = user_cmd;
      telemetry_.out = ctrl_out;
      telemetry_.last_action = controller_.LastAction();
      telemetry_.loop_ticks = total_ticks;
      telemetry_.loop_hz = measured_hz;
      telemetry_.motors_hw_enabled = motors_hw_enabled_;

      if (capture || trace_running_) {
        if (!trace_running_) trace_index = {};
        const auto fixed = [](float v) -> std::int16_t {
          return std::isfinite(v) ? static_cast<std::int16_t>(std::clamp(v, -32767.f, 32767.f))
                                  : INT16_MIN;
        };
        std::array<std::int16_t, 4> measured{};
        for (unsigned k = 0; k < 4; ++k) measured[k] = fixed(measured_hip[k] * 1000.f);
        auto& f = trace_data[trace_index.Push()];
        f = {now_us, period_us, total_ticks, state.q_hip, state.dq_hip, ctrl_out.q_hip_target,
             measured, {fixed(state.dq_wheel[0] * 100.f), fixed(state.dq_wheel[1] * 100.f)},
             telemetry_.last_action, ctrl_out.terms, ctrl_out.tau_hip, ctrl_out.tau_wheel,
             fixed(state.up_in_body[2] * 10000.f), fixed(state.gyro_body[1] * 1000.f),
             wheel_current, ages, sent_hips_,
             static_cast<std::uint8_t>(rejected | rejected_hips_.load()),
             static_cast<std::uint8_t>(motors_hw_enabled_ | (ctrl_out.policy_updated << 1U) |
                 ((ctrl_out.force_pure_torque || mit_exec_mode_ == MitExecMode::kPureTorque) << 2U) |
                 (state.imu_online << 3U) | (state.hips_online << 4U) | (state.wheels_online << 5U)),
             ctrl_out.mode, ctrl_out.fault};
        trace_running_ = motors_hw_enabled_;
      }
      xSemaphoreGive(ctrl_mutex_);
    } else {
      missed_lock = true;
    }
  }
}

bool ChassisBalanceApp::TryCopyTelemetry(TelemetrySnapshot& out,
                                         std::uint32_t timeout_ms) const {
  if (ctrl_mutex_ != nullptr &&
      xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
    out = telemetry_;
    xSemaphoreGive(ctrl_mutex_);
    return true;
  }
  return false;
}

TelemetrySnapshot ChassisBalanceApp::CopyTelemetry() const {
  TelemetrySnapshot snap{};
  TryCopyTelemetry(snap, 20U);
  return snap;
}

void ChassisBalanceApp::DisarmAndStop() {
  // Publish stop generation and cleanup together before another task can arm.
  taskENTER_CRITICAL();
  const std::uint32_t my_stop_gen = stop_gen_.Invalidate();
  armed_.store(false, std::memory_order_seq_cst);
  pending_hip_zero_capture_.store(false, std::memory_order_seq_cst);
  pending_timed_run_.store(false, std::memory_order_seq_cst);
  disarm_cleanup_req_.store(true, std::memory_order_seq_cst);
  taskEXIT_CRITICAL();
  if (ctrl_mutex_ != nullptr && xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(30)) == pdTRUE) {
    const std::uint32_t now_ms = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
    armed_.store(false, std::memory_order_seq_cst);
    pending_hip_zero_capture_.store(false, std::memory_order_seq_cst);
    pending_timed_run_.store(false, std::memory_order_seq_cst);
    bench_override_active_ = false;
    deadman_gate_.Latch(CurrentCmdSeq(now_ms), true);
    controller_.Reset();
    StartPacedDisable();
    if (stop_gen_.Matches(my_stop_gen)) {
      disarm_cleanup_req_.store(false, std::memory_order_seq_cst);
    }
    xSemaphoreGive(ctrl_mutex_);
  }
}

std::array<std::uint8_t, sizeof(ds5_telemetry_frame_t)> ChassisBalanceApp::BuildTelemetryFrame(
    std::uint8_t seq, const ds5_remote::RemoteState& ds5_state, std::uint32_t now_ms) const {
  const auto clamp_i16 = [](float val) -> std::int16_t {
    if (!std::isfinite(val)) return 0;
    const long r = std::lround(val);
    return static_cast<std::int16_t>(r < -32767L ? -32767L : (r > 32767L ? 32767L : r));
  };
  const auto clamp_u16 = [](std::uint32_t val) -> std::uint16_t {
    return static_cast<std::uint16_t>(val > 65535U ? 65535U : val);
  };

  TelemetrySnapshot t{};
  control::RlModelKind model_kind = control::RlModelKind::kChassisOnly;
  MitExecMode mit_mode = MitExecMode::kPureTorque;
  float torque_scale = 1.0f;
  std::array<std::uint8_t, control::kRlNumWheels> w_esc{2, 4};
  std::array<float, control::kRlNumWheels> w_sgn{1.0f, -1.0f};
  drivers::ImuAxisMap axis_map{};
  PolicyStats ps{};

  control::RlFault saved_last_fault = control::RlFault::kNone;

  if (ctrl_mutex_ != nullptr && xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(5)) == pdTRUE) {
    t = telemetry_;
    saved_last_fault = last_fault_;
    model_kind = controller_.Params().model_kind;
    mit_mode = mit_exec_mode_;
    torque_scale = controller_.TorqueScale();
    w_esc = wheel_esc_ids_;
    w_sgn = wheel_signs_;
    axis_map = imu_axis_map_;
    ps = policy_runner_.Stats(model_kind);
    xSemaphoreGive(ctrl_mutex_);
  }

  ds5_telemetry_frame_t tlm{};
  tlm.uptime_ms = now_ms;
  tlm.rl_mode = static_cast<std::uint8_t>(t.out.mode);
  const auto effective_fault =
      (t.out.fault != control::RlFault::kNone) ? t.out.fault : saved_last_fault;
  tlm.rl_fault = static_cast<std::uint8_t>(effective_fault);

  std::uint8_t sflags = 0U;
  if (armed_.load(std::memory_order_relaxed)) sflags |= DS5_TLM_STATUS_ARMED;
  if (t.motors_hw_enabled) sflags |= DS5_TLM_STATUS_HW_ENABLED;
  if (t.state.imu_online) sflags |= DS5_TLM_STATUS_IMU_ONLINE;
  if (t.state.hips_online) sflags |= DS5_TLM_STATUS_HIPS_ONLINE;
  if (t.state.wheels_online) sflags |= DS5_TLM_STATUS_WHEELS_ONLINE;
  if (ds5_state.online && ds5_state.bt_connected) sflags |= DS5_TLM_STATUS_DS5_ONLINE;
  if (ds5_state.online && ds5_state.enabled) sflags |= DS5_TLM_STATUS_DS5_DEADMAN;
  if (model_kind == control::RlModelKind::kFullVehicle) sflags |= DS5_TLM_STATUS_FULL_MODEL;
  tlm.status_flags = sflags;

  std::uint8_t cflags = 0U;
  if (mit_mode == MitExecMode::kPureTorque) cflags |= DS5_TLM_CFG_PURE_TORQUE;
  const std::uint8_t wl_idx = (w_esc[0] >= 1U && w_esc[0] <= 4U) ? (w_esc[0] - 1U) : 0U;
  const std::uint8_t wr_idx = (w_esc[1] >= 1U && w_esc[1] <= 4U) ? (w_esc[1] - 1U) : 0U;
  cflags |= static_cast<std::uint8_t>((wl_idx & 0x3U) << DS5_TLM_CFG_WL_ESC_SHIFT);
  cflags |= static_cast<std::uint8_t>((wr_idx & 0x3U) << DS5_TLM_CFG_WR_ESC_SHIFT);
  if (w_sgn[0] < 0.0f) cflags |= DS5_TLM_CFG_WL_SIGN_NEG;
  if (w_sgn[1] < 0.0f) cflags |= DS5_TLM_CFG_WR_SIGN_NEG;
  tlm.config_flags = cflags;

  tlm.q_body[0] = clamp_i16(t.imu.quat.w * 32767.0f);
  tlm.q_body[1] = clamp_i16(t.imu.quat.x * 32767.0f);
  tlm.q_body[2] = clamp_i16(t.imu.quat.y * 32767.0f);
  tlm.q_body[3] = clamp_i16(t.imu.quat.z * 32767.0f);

  for (std::size_t i = 0; i < 3; ++i) {
    tlm.gyro_mrad_s[i] = clamp_i16(t.imu.gyro_body[i] * 1000.0f);
    tlm.acc_cm_s2[i] = clamp_i16(t.imu.acc_body[i] * 100.0f);
  }

  std::uint8_t online_mask = 0U;
  std::int32_t max_temp = 0;

  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    drivers::MitFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t bus = 0;
    const bool seen = ReadHipSnapshot(k, fb, ms, bus, cnt);
    const bool mit_online =
        seen && drivers::SafeElapsedMs(now_ms, ms) <= kMotorTimeoutMs && fb.state < 8U;
    const bool hb_online =
        hip_slots_[k].heartbeat_seen.load(std::memory_order_acquire) &&
        drivers::SafeElapsedMs(now_ms, hip_slots_[k].heartbeat_last_ms.load(std::memory_order_relaxed)) <=
            kHipHeartbeatTimeoutMs;
    if (mit_online || hb_online) {
      online_mask |= static_cast<std::uint8_t>(1U << k);
    }
    if (seen && static_cast<std::int32_t>(fb.mos_temp) > max_temp) {
      max_temp = static_cast<std::int32_t>(fb.mos_temp);
    }
    tlm.q_hip_mrad[k] = clamp_i16(t.state.q_hip[k] * 1000.0f);
    tlm.p_hip_raw_mrad[k] = seen ? clamp_i16(fb.position * 1000.0f) : 0;
    tlm.tau_hip_cNm[k] = clamp_i16(t.out.tau_hip[k] * 100.0f);
  }

  for (std::size_t w = 0; w < control::kRlNumWheels; ++w) {
    drivers::DjiFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t bus = 0;
    const bool seen = ReadWheelSnapshot(w, fb, ms, bus, cnt);
    if (seen && drivers::SafeElapsedMs(now_ms, ms) <= kMotorTimeoutMs && fb.temperature_c <= 80U) {
      online_mask |= static_cast<std::uint8_t>(1U << (4U + w));
    }
    if (seen && static_cast<std::int32_t>(fb.temperature_c) > max_temp) {
      max_temp = static_cast<std::int32_t>(fb.temperature_c);
    }
    tlm.dq_wheel_cs[w] = clamp_i16(t.state.dq_wheel[w] * 100.0f);
    tlm.tau_wheel_mNm[w] = clamp_i16(t.out.tau_wheel[w] * 1000.0f);
  }

  tlm.cmd_vx_mmps = clamp_i16(t.cmd.vx * 1000.0f);
  tlm.cmd_wz_mrad_s = clamp_i16(t.cmd.wz * 1000.0f);
  tlm.cmd_dz_tenth_mm = clamp_i16(t.cmd.dz * 10000.0f);

  const long scale_pct = std::lround(torque_scale * 100.0f);
  tlm.torque_scale_pct =
      static_cast<std::uint8_t>(scale_pct < 0L ? 0L : (scale_pct > 100L ? 100L : scale_pct));

  const std::int8_t axis_signs[3] = {
      axis_map.sign[0] < 0.0f ? static_cast<std::int8_t>(-1) : static_cast<std::int8_t>(1),
      axis_map.sign[1] < 0.0f ? static_cast<std::int8_t>(-1) : static_cast<std::int8_t>(1),
      axis_map.sign[2] < 0.0f ? static_cast<std::int8_t>(-1) : static_cast<std::int8_t>(1),
  };
  std::uint8_t axis_code = 0U;
  ds5_pack_imu_axis_code(axis_map.axis.data(), axis_signs, &axis_code);
  tlm.imu_axis_code = axis_code;

  tlm.loop_hz = clamp_u16(t.loop_hz);
  tlm.infer_last_us = clamp_u16(ps.last_us);
  tlm.infer_max_us = clamp_u16(ps.max_us);
  tlm.motor_online_mask = online_mask;
  tlm.max_motor_temp_c =
      static_cast<std::uint8_t>(max_temp < 0 ? 0 : (max_temp > 255 ? 255 : max_temp));
  tlm.ds5_battery = ds5_state.battery;
  tlm.link_meta = 0U;

  return ds5_remote::Receiver::FinalizeTelemetry(tlm, seq);
}

bool ChassisBalanceApp::FloorBusyLocked(std::uint32_t now_ms) const {
  return IsBusyForConfigMutationLocked() || motors_hw_enabled_ || enabled_hip_mask_ ||
         enable_hip_mask_ || active_wheel_bus_mask_ || warmup_ticks_remaining_ ||
         floor_estop_ || imu_reinit_req_ || imu_recal_req_ || imu_calibrating_ ||
         async_imu_ack_waiting_ || (remote_fn_ && remote_fn_(remote_ctx_, now_ms).enabled);
}

bool ChassisBalanceApp::StartFloor(const ds5_app_cmd_frame_t& cmd, std::uint32_t now_ms,
                                   bool cli, ds5_remote::floor::Ack& ack) {
  using namespace ds5_remote::floor;
  std::uint32_t detail = ValidArgs(cmd) ? 0U : DS5_FLOOR_ARGUMENT;
  const auto gen = stop_gen_.Capture();
  if (!ctrl_mutex_ || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(5)) != pdTRUE) {
    ack = Encode(cmd.seq, detail | DS5_FLOOR_BUSY);
    return true;
  }
  if (FloorBusyLocked(now_ms) || (cli && floor_cli_ready_)) detail |= DS5_FLOOR_BUSY;
  if (!stop_gen_.Matches(gen)) detail |= DS5_FLOOR_CHANGED;
  if (!cli) {
    const auto match = floor_requests_.Lookup(cmd, now_ms, ack);
    if (match != Requests::Match::New) {
      if (match == Requests::Match::Conflict) {
        // The existing reservation itself is not an armed condition.
        if (floor_active_ && !floor_cli_) detail &= ~DS5_FLOOR_BUSY;
        ack = Encode(cmd.seq, detail | DS5_FLOOR_ARGUMENT);
      } else if (match == Requests::Match::Busy) {
        ack = Encode(cmd.seq, detail | DS5_FLOOR_BUSY);
      }
      xSemaphoreGive(ctrl_mutex_);
      return match != Requests::Match::Pending;
    }
    floor_requests_.Start(cmd);
  }
  // The H723 image has no two reserved independently erasable HZC1 units.
  // Never substitute the boot preset or mutable runtime offsets for a record.
  if (cmd.arg_u8 == 2 && !detail) detail = DS5_FLOOR_NO_RECORD;
  if (detail) {
    ack = Encode(cmd.seq, detail);
    if (!cli) floor_requests_.Finish(ack, now_ms);
    xSemaphoreGive(ctrl_mutex_);
    return true;
  }

  floor::Counts baseline{};
  for (unsigned i = 0; i < 4; ++i) {
    drivers::MitFeedback fb{};
    std::uint32_t ms{};
    std::uint8_t bus{};
    ReadHipSnapshot(i, fb, ms, bus, baseline[i]);
  }
  floor_capture_.Begin(now_ms, baseline);
  floor_active_ = true;
  floor_cli_ = cli;
  floor_seq_ = cmd.seq;
  floor_op_ = cmd.arg_u8;
  floor_gen_ = gen;
  floor_cfg_ = config_version_;
  xSemaphoreGive(ctrl_mutex_);
  RequestHipPing(true);
  return false;
}

// Control task, under ctrl_mutex_. No pings, enable/zero commands or writes.
void ChassisBalanceApp::StepFloorLocked(std::uint32_t now_ms) {
  // This board has neither independent axle-x/contact witnesses nor a
  // commissioned bus manifest. An unobserved contact is bit 19. Bit 18
  // requires actual evidence of lost support or an invalid support plane.
  const floor::Reference ref{};
  std::uint32_t detail = 0;
  if (!stop_gen_.Matches(floor_gen_) || config_version_ != floor_cfg_)
    detail |= DS5_FLOOR_CHANGED;
  if (disarm_cleanup_req_ || armed_ || floor_estop_ || imu_reinit_req_ ||
      (remote_fn_ && remote_fn_(remote_ctx_, now_ms).enabled))
    detail |= DS5_FLOOR_BUSY;
  if (!detail) {
    std::array<floor::Sample, 4> samples{};
    for (unsigned i = 0; i < 4; ++i) {
      auto& s = samples[i];
      s.seen = ReadHipSnapshot(i, s.fb, s.ms, s.bus, s.count);
    }
    const auto imu = floor::CheckImu(imu_state_.online, imu_state_.gyro_body,
                                     imu_state_.acc_body, imu_state_.up_in_body, ref.plane);
    if (!floor_capture_.Step(now_ms, samples, hip_ids_, hip_range_, ref, imu)) return;
  }
  const auto result = floor_capture_.Finish(floor_op_, ref, kPresetHipZeroOffsets, hip_signs_,
                                             detail);
  detail = result.detail;
  if (!stop_gen_.Matches(floor_gen_)) detail |= DS5_FLOOR_CHANGED;
  const auto ack = ds5_remote::floor::Encode(floor_seq_, detail, result.canonical);
  if (floor_cli_) {
    floor_cli_ack_ = ack;
    floor_cli_ready_.store(true, std::memory_order_release);
  } else {
    floor_requests_.Finish(ack, now_ms);
    floor_ack_ = ack;
    floor_ready_.store(true, std::memory_order_release);
  }
  floor_active_ = false;
}

bool ChassisBalanceApp::PollAsyncAck(
    std::uint32_t now_ms, std::array<std::uint8_t, sizeof(ds5_ack_frame_t)>& ack_out) {
  if (floor_ready_.exchange(false, std::memory_order_acq_rel)) {
    ack_out = floor_ack_;
    return true;
  }
  if (async_imu_ack_ready_.exchange(false, std::memory_order_acq_rel)) {
    ack_out = async_imu_ack_bytes_;
    return true;
  }

  if (pending_hip_zero_capture_.load(std::memory_order_seq_cst) &&
      static_cast<std::int32_t>(now_ms - pending_hip_zero_deadline_ms_) >= 0) {
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
      if (!pending_hip_zero_capture_.exchange(false, std::memory_order_seq_cst)) return false;
      ack_out = ds5_remote::Receiver::EncodeAck(pending_hip_zero_seq_, DS5_ACT_ZERO_HIPS_NOMINAL,
                                                DS5_ACK_ERR_UNSUPPORTED);
      return true;
    }
    if (!pending_hip_zero_capture_.exchange(false, std::memory_order_seq_cst)) {
      xSemaphoreGive(ctrl_mutex_);
      return false;
    }
    if (IsBusyForConfigMutationLocked() || !stop_gen_.Matches(pending_hip_zero_gen_) ||
        config_version_ != pending_hip_zero_cfg_ver_) {
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(pending_hip_zero_seq_, DS5_ACT_ZERO_HIPS_NOMINAL,
                                                DS5_ACK_ERR_ARMED);
      return true;
    }

    std::array<float, control::kRlNumHips> new_offsets{};
    std::array<std::int16_t, 4> res_mrad{};
    std::uint32_t missing_mask = 0U;
    const auto nom = controller_.Params().nom_hips;

    for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
      drivers::MitFeedback fb{};
      std::uint32_t ms = 0, cnt = 0;
      std::uint8_t bus = 0;
      if (!ReadHipSnapshot(k, fb, ms, bus, cnt) ||
          drivers::SafeElapsedMs(now_ms, ms) > kMotorTimeoutMs) {
        missing_mask |= (1U << k);
        continue;
      }
      const float sgn = hip_signs_[k] >= 0.0f ? 1.0f : -1.0f;
      new_offsets[k] = fb.position - sgn * nom[k];
      res_mrad[k] = static_cast<std::int16_t>(std::lround(new_offsets[k] * 1000.0f));
    }

    if (missing_mask != 0U) {
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(pending_hip_zero_seq_, DS5_ACT_ZERO_HIPS_NOMINAL,
                                                DS5_ACK_ERR_SENSOR_OFFLINE, {0, 0, 0, 0},
                                                missing_mask);
      return true;
    }

    if (!stop_gen_.Matches(pending_hip_zero_gen_) ||
        disarm_cleanup_req_.load(std::memory_order_seq_cst) ||
        config_version_ != pending_hip_zero_cfg_ver_) {
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(pending_hip_zero_seq_, DS5_ACT_ZERO_HIPS_NOMINAL,
                                                DS5_ACK_ERR_ARMED);
      return true;
    }

    hip_zero_offsets_ = new_offsets;
    MarkConfigModifiedLocked(false);
    xSemaphoreGive(ctrl_mutex_);
    ack_out = ds5_remote::Receiver::EncodeAck(pending_hip_zero_seq_, DS5_ACT_ZERO_HIPS_NOMINAL,
                                              DS5_ACK_OK, res_mrad);
    return true;
  }

  if (pending_timed_run_.load(std::memory_order_seq_cst) &&
      static_cast<std::int32_t>(now_ms - pending_timed_run_deadline_ms_) >= 0) {
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
      if (!pending_timed_run_.exchange(false, std::memory_order_seq_cst)) return false;
      ack_out = ds5_remote::Receiver::EncodeAck(pending_timed_run_seq_, DS5_ACT_TIMED_RUN,
                                                DS5_ACK_ERR_UNSUPPORTED);
      return true;
    }
    if (!pending_timed_run_.exchange(false, std::memory_order_seq_cst)) {
      xSemaphoreGive(ctrl_mutex_);
      return false;
    }
    if (disable_tracker_.StopIncomplete()) {
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(pending_timed_run_seq_, DS5_ACT_TIMED_RUN,
                                                DS5_ACK_ERR_SENSOR_OFFLINE, {0, 0, 0, 0}, 0x200U);
      return true;
    }
    if (IsBusyForConfigMutationLocked() || !stop_gen_.Matches(pending_timed_run_gen_) ||
        config_version_ != pending_timed_run_cfg_ver_) {
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(pending_timed_run_seq_, DS5_ACT_TIMED_RUN,
                                                DS5_ACK_ERR_ARMED);
      return true;
    }
    if (!imu_state_.online) {
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(pending_timed_run_seq_, DS5_ACT_TIMED_RUN,
                                                DS5_ACK_ERR_SENSOR_OFFLINE, {0, 0, 0, 0}, 0x100U);
      return true;
    }
    const std::uint32_t online_mask = CollectOnlineMotorMask(now_ms);
    const std::uint32_t missing_mask = (~online_mask) & 0x3FU;
    if (missing_mask != 0U) {
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(pending_timed_run_seq_, DS5_ACT_TIMED_RUN,
                                                DS5_ACK_ERR_SENSOR_OFFLINE, {0, 0, 0, 0},
                                                missing_mask);
      return true;
    }
    if (!stop_gen_.Matches(pending_timed_run_gen_) ||
        disarm_cleanup_req_.load(std::memory_order_seq_cst) ||
        config_version_ != pending_timed_run_cfg_ver_) {
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(pending_timed_run_seq_, DS5_ACT_TIMED_RUN,
                                                DS5_ACK_ERR_ARMED);
      return true;
    }
    const auto fault = StartFaultLocked(now_ms);
    if (fault != control::RlFault::kNone) {
      last_fault_ = fault;
      deadman_gate_.Latch(CurrentCmdSeq(now_ms), true);
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(pending_timed_run_seq_, DS5_ACT_TIMED_RUN,
          DS5_ACK_ERR_NOT_STATIONARY, {static_cast<std::int16_t>(fault), 0, 0, 0});
      return true;
    }
    controller_.Reset();
    bench_cmd_ = pending_timed_run_cmd_;
    bench_end_ms_ = now_ms + static_cast<std::uint32_t>(pending_timed_run_dur_ms_);
    active_run_gen_ = pending_timed_run_gen_;
    bench_override_active_ = true;
    armed_.store(true, std::memory_order_seq_cst);
    if (!stop_gen_.Matches(pending_timed_run_gen_) ||
        disarm_cleanup_req_.load(std::memory_order_seq_cst)) {
      armed_.store(false, std::memory_order_seq_cst);
      bench_override_active_ = false;
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(pending_timed_run_seq_, DS5_ACT_TIMED_RUN,
                                                DS5_ACK_ERR_ARMED);
      return true;
    }
    xSemaphoreGive(ctrl_mutex_);
    ack_out = ds5_remote::Receiver::EncodeAck(
        pending_timed_run_seq_, DS5_ACT_TIMED_RUN, DS5_ACK_OK,
        {static_cast<std::int16_t>(pending_timed_run_dur_ms_), 0, 0, 0});
    return true;
  }

  return false;
}

std::uint8_t ChassisBalanceApp::ReadHipDiagnostic(
    const ds5_app_cmd_frame_t& cmd, std::uint32_t now_ms,
    std::array<std::uint8_t, sizeof(ds5_ack_frame_t)>& ack_out,
    std::uint8_t (&text)[DS5_CLI_RX_CHUNK_BYTES]) {
  const bool raw_diagnostic = cmd.arg_u8 >= 4U && cmd.arg_u8 < 8U;
  const bool has_extra_args = cmd.arg_i16[0] || cmd.arg_i16[1] || cmd.arg_i16[2] ||
                             cmd.arg_i16[3] || cmd.arg_f32[0] != 0.0f ||
                             cmd.arg_f32[1] != 0.0f || cmd.arg_f32[2] != 0.0f;
  if (cmd.arg_u8 >= 61U || has_extra_args) {
    ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
    return 0;
  }
  if (!ctrl_mutex_ || xSemaphoreTake(ctrl_mutex_, 0) != pdTRUE) {
    ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
    return 0;
  }
  if (cmd.arg_u8 >= 57U) {
    const auto& slot = hip_slots_[cmd.arg_u8 - 57U];
    taskENTER_CRITICAL();
    const std::array<std::uint32_t, 2> values{slot.setup_count, slot.setup_last_ms};
    const auto raw_count = slot.raw_rx_count;
    taskEXIT_CRITICAL();
    xSemaphoreGive(ctrl_mutex_);
    std::array<std::int16_t, 4> packed{};
    std::memcpy(packed.data(), values.data(), sizeof(packed));
    ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_OK, packed, raw_count);
    return 0U;
  }
  if ((cmd.arg_u8 >= 8U && cmd.arg_u8 < 35U) || cmd.arg_u8 >= 39U) {
    const bool extra = cmd.arg_u8 >= 39U;
    const std::size_t selector = cmd.arg_u8 - (extra ? 39U : 8U);
    const std::size_t pages = extra ? 6U : 9U;
    const std::size_t bus = selector / pages;
    const std::size_t page = selector % pages;
    const std::size_t cache_index = bus + (extra ? kCanBusCount : 0U);
    // Capture once per page cycle so reading ECR/PSR does not consume their
    // hardware history nine times or mix timestamps within the same snapshot.
    auto* values = extra ? can_extra_diag_cache_[bus].data() : can_diag_cache_[bus].data();
    const auto value_count = extra ? can_extra_diag_cache_[bus].size()
                                   : can_diag_cache_[bus].size();
    if (page == 0U || !can_diag_cache_valid_[cache_index]) {
      taskENTER_CRITICAL();
      const bool valid = extra
          ? mc02_fdcan_clear_snapshot(bus, values) && mc02_fdcan_misc_snapshot(bus, values + 8U)
          : mc02_fdcan_snapshot(bus, values) && mc02_fdcan_tx_snapshot(bus, values + 17U) &&
            mc02_fdcan_error_snapshot(bus, values + 25U);
      taskEXIT_CRITICAL();
      can_diag_cache_valid_[cache_index] = valid;
      can_diag_cache_ms_[cache_index] = now_ms;
    }
    std::array<std::uint32_t, 3> words{};
    for (std::size_t i = 0; i < words.size(); ++i) {
      const auto index = page * words.size() + i;
      if (index < value_count) words[i] = values[index];
    }
    const bool valid = can_diag_cache_valid_[cache_index];
    const auto stamp = can_diag_cache_ms_[cache_index];
    xSemaphoreGive(ctrl_mutex_);
    std::array<std::int16_t, 4> packed{};
    std::memcpy(packed.data(), words.data(), sizeof(packed));
    ack_out = ds5_remote::Receiver::EncodeAck(
        cmd.seq, cmd.cmd_id, valid ? DS5_ACK_OK : DS5_ACK_ERR_UNSUPPORTED, packed, words[2]);
    const int size = std::snprintf(
        reinterpret_cast<char*>(text), sizeof(text), "%s%u p%u t%08lx %08lx %08lx %08lx\r\n",
        extra ? "CEX" : "CAN",
        static_cast<unsigned>(bus + 1U), static_cast<unsigned>(page),
        static_cast<unsigned long>(stamp), static_cast<unsigned long>(words[0]),
        static_cast<unsigned long>(words[1]), static_cast<unsigned long>(words[2]));
    return size > 0 && static_cast<std::size_t>(size) < sizeof(text)
               ? static_cast<std::uint8_t>(size) : 0U;
  }
  if (cmd.arg_u8 >= 35U && cmd.arg_u8 < 39U) {
    const auto k = cmd.arg_u8 - 35U;
    const auto& slot = hip_slots_[k];
    taskENTER_CRITICAL();
    const std::array<std::uint32_t, 2> stamps{slot.last_ms, slot.heartbeat_last_ms.load()};
    const auto count = slot.heartbeat_count;
    taskEXIT_CRITICAL();
    xSemaphoreGive(ctrl_mutex_);
    std::array<std::int16_t, 4> packed{};
    std::memcpy(packed.data(), stamps.data(), sizeof(packed));
    ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_OK, packed, count);
    const int size = std::snprintf(
        reinterpret_cast<char*>(text), sizeof(text), "HB%u n%08lx mit%08lx hb%08lx\r\n",
        static_cast<unsigned>(k), static_cast<unsigned long>(count),
        static_cast<unsigned long>(stamps[0]), static_cast<unsigned long>(stamps[1]));
    return size > 0 && static_cast<std::size_t>(size) < sizeof(text)
               ? static_cast<std::uint8_t>(size) : 0U;
  }
  const std::size_t k = raw_diagnostic ? cmd.arg_u8 - 4U : cmd.arg_u8;
  if (raw_diagnostic) {
    const auto& slot = hip_slots_[k];
    taskENTER_CRITICAL();
    const auto payload = slot.raw_data;
    const auto count = slot.raw_rx_count;
    const auto stamp = slot.raw_last_ms;
    const auto dlc = slot.raw_dlc;
    const auto raw_bus = slot.raw_bus;
    const auto queued = slot.query_enqueue_count;
    const auto failed = slot.query_fail_count;
    const auto tx_bus = ResolveHipBus(slot, false, 0U, kCanBusCount);
    taskEXIT_CRITICAL();
    xSemaphoreGive(ctrl_mutex_);
    std::array<std::int16_t, 4> raw_bytes{};
    std::memcpy(raw_bytes.data(), payload.data(), payload.size());
    ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_OK, raw_bytes, count);
    const int size = std::snprintf(
        reinterpret_cast<char*>(text), sizeof(text),
        "RX%u t%08lx b%u/%u d%u tx%08lx f%08lx\r\n", static_cast<unsigned>(k),
        static_cast<unsigned long>(stamp), dlc ? raw_bus + 1U : 0U,
        tx_bus < kCanBusCount ? static_cast<unsigned>(tx_bus + 1U) : 0U,
        static_cast<unsigned>(dlc), static_cast<unsigned long>(queued),
        static_cast<unsigned long>(failed));
    return size > 0 && static_cast<std::size_t>(size) < sizeof(text)
               ? static_cast<std::uint8_t>(size) : 0U;
  }

  drivers::MitFeedback fb{};
  std::uint32_t last_ms = 0, count = 0;
  std::uint8_t bus = 0;
  const bool seen = ReadHipSnapshot(k, fb, last_ms, bus, count);
  const auto& slot = hip_slots_[k];
  const bool heartbeat = slot.heartbeat_seen.load(std::memory_order_acquire);
  const std::uint32_t heartbeat_ms = slot.heartbeat_last_ms.load(std::memory_order_relaxed);
  unsigned bus_number = seen ? bus + 1U : 0U;
  if (!seen && slot.bus_known.load(std::memory_order_acquire)) {
    bus_number = slot.known_bus.load(std::memory_order_relaxed) + 1U;
  }
  const unsigned id = hip_ids_[k];
  const float sign = hip_signs_[k] >= 0.0f ? 1.0f : -1.0f;
  const float q = sign * (fb.position - hip_zero_offsets_[k]);
  xSemaphoreGive(ctrl_mutex_);

  // Ages are milliseconds. 65535 means never seen; 65534 is the saturation value.
  const auto age = [now_ms](bool available, std::uint32_t stamp) -> unsigned {
    return available ? std::min<std::uint32_t>(drivers::SafeElapsedMs(now_ms, stamp), 65534U)
                     : 65535U;
  };
  const auto mrad = [](float radians) -> std::int16_t {
    return static_cast<std::int16_t>(std::lround(std::clamp(radians * 1000.0f, -32768.0f, 32767.0f)));
  };
  const std::int16_t raw = seen ? mrad(fb.position) : 0;
  const std::int16_t calibrated = seen ? mrad(q) : 0;
  const std::int16_t state = seen ? static_cast<std::int16_t>(fb.state) : -1;
  const int size = std::snprintf(
      reinterpret_cast<char*>(text), sizeof(text),
      "HIP %02X %s id%u b%u s%d p%d q%d a%u h%u\r\n",
      static_cast<unsigned>(cmd.seq), kHipLabels[k], id, bus_number, static_cast<int>(state),
      static_cast<int>(raw), static_cast<int>(calibrated), age(seen, last_ms),
      age(heartbeat, heartbeat_ms));
  if (size < 0 || static_cast<std::size_t>(size) >= sizeof(text)) {
    ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
    return 0;
  }
  ack_out = ds5_remote::Receiver::EncodeAck(
      cmd.seq, cmd.cmd_id, DS5_ACK_OK,
      {raw, calibrated, state, static_cast<std::int16_t>(bus_number)}, count);
  return static_cast<std::uint8_t>(size);
}

bool ChassisBalanceApp::HandleAppCommand(
    const ds5_app_cmd_frame_t& cmd, std::uint32_t now_ms,
    std::array<std::uint8_t, sizeof(ds5_ack_frame_t)>& ack_out) {
  const auto encode_offsets_mrad = [&](const std::array<float, control::kRlNumHips>& offs) {
    std::array<std::int16_t, 4> out{};
    for (std::size_t k = 0; k < 4; ++k) {
      out[k] = static_cast<std::int16_t>(std::lround(offs[k] * 1000.0f));
    }
    return out;
  };

  switch (cmd.cmd_id) {
    case DS5_ACT_STAND_PREFLIGHT: {
      // A snapshot only. Do not call the arm path, mutate a latch, reset a window or send CAN.
      using Preflight = ds5_remote::StandPreflight;
      if (!Preflight::Valid(cmd)) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      if (!ctrl_mutex_ || xSemaphoreTake(ctrl_mutex_, 0) != pdTRUE) {
        ack_out = Preflight::Encode(cmd, true, false, 0, 0);
        return true;
      }
      const auto generation = stop_gen_.Capture();
      const auto stamp = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
      const auto& p = controller_.Params();
      const auto cfg = config_version_;
      const bool p2 = active_profile_idx_ == 2 && p.standup_mode == control::StandupMode::kRlUnifiedHeadless &&
          p.model_kind == control::RlModelKind::kChassisOnly && policy_runner_.Ready(p.model_kind) &&
          mit_exec_mode_ == MitExecMode::kPureTorque && p.torque_scale == 1.0f &&
          p.hw_hip_torque_limit == 12.5f && p.hw_wheel_torque_limit == 3.0f &&
          p.start_min_up_z == 0.94f && p.run_min_up_z == 0.80f &&
          p.hard_hip_angle_limit == 0.80f && p.hard_pair_diff_min == -1.16f && p.hard_pair_diff_max == 1.06f;
      const bool busy = IsBusyForConfigMutationLocked() || motors_hw_enabled_ || enabled_hip_mask_ ||
          enable_hip_mask_ || active_wheel_bus_mask_ || warmup_ticks_remaining_ || imu_calibrating_ ||
          imu_recal_req_ || imu_reinit_req_ || async_imu_ack_waiting_ || diagnostic_poll_until_ms_ ||
          pending_clear_hip_mask_ || controller_.Mode() != control::RlMode::kDisabled ||
          (remote_fn_ && remote_fn_(remote_ctx_, stamp).enabled);
      const auto fault = last_fault_ != control::RlFault::kNone ? last_fault_ : StartFaultLocked(stamp);
      const bool stopped = !stop_gen_.Matches(generation) || disarm_cleanup_req_.load();
      xSemaphoreGive(ctrl_mutex_);
      ack_out = Preflight::Encode(cmd, busy || stopped, p2, static_cast<std::uint8_t>(fault), cfg);
      return true;
    }

    case DS5_ACT_ZERO_HIPS_FLOOR:
      return StartFloor(cmd, now_ms, false, ack_out);

    case DS5_ACT_ZERO_HIPS_MEASURED: {
      const bool vertical_shin = cmd.arg_u8 >= 2U;
      const bool apply = (cmd.arg_u8 & 1U) != 0U;
      if (cmd.arg_u8 > 3U || (vertical_shin &&
          (cmd.arg_i16[0] || cmd.arg_i16[1] || cmd.arg_i16[2] || cmd.arg_i16[3])) ||
          cmd.arg_f32[0] != 0.0f ||
          cmd.arg_f32[1] != 0.0f || cmd.arg_f32[2] != 0.0f) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      if (!ctrl_mutex_ || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      const auto gen = stop_gen_.Capture();
      if (IsBusyForConfigMutationLocked() || motors_hw_enabled_ ||
          enabled_hip_mask_ != 0U || enable_hip_mask_ != 0U || active_wheel_bus_mask_ != 0U ||
          warmup_ticks_remaining_ != 0U || imu_calibrating_ || imu_recal_req_ || imu_reinit_req_ ||
          (remote_fn_ && remote_fn_(remote_ctx_, now_ms).enabled)) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      std::array<float, 4> raw{};
      std::uint32_t missing = 0U, oldest = 0U, newest = kMotorTimeoutMs;
      bool moving = false;
      for (std::size_t k = 0; k < raw.size(); ++k) {
        drivers::MitFeedback feedback{};
        std::uint32_t stamp = 0U, count = 0U;
        std::uint8_t bus = 0U;
        const bool seen = ReadHipSnapshot(k, feedback, stamp, bus, count);
        const auto age = drivers::SafeElapsedMs(now_ms, stamp);
        if (!seen || age > kMotorTimeoutMs || feedback.state != 0U) {
          missing |= 1U << k;
          continue;
        }
        oldest = std::max(oldest, age);
        newest = std::min(newest, age);
        raw[k] = feedback.position;
        moving |= !std::isfinite(feedback.velocity) ||
                  std::abs(feedback.velocity) > 0.05f + 2.0f * hip_range_.v_max / 4095.0f;
      }
      if (missing != 0U || !imu_state_.online) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(
            cmd.seq, cmd.cmd_id, DS5_ACK_ERR_SENSOR_OFFLINE, {}, missing);
        return true;
      }
      if (vertical_shin && (!std::isfinite(imu_state_.up_in_body[0]) ||
          !std::isfinite(imu_state_.up_in_body[1]) ||
          !std::isfinite(imu_state_.up_in_body[2]) || imu_state_.up_in_body[2] < 0.998f ||
          std::abs(imu_state_.up_in_body[0]) > 0.035f ||
          std::abs(imu_state_.up_in_body[1]) > 0.035f)) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_NOT_STATIONARY);
        return true;
      }
      float gyro_norm_squared = 0.0f;
      for (const auto rate : imu_state_.gyro_body) gyro_norm_squared += rate * rate;
      if (moving || oldest - newest > 40U || !std::isfinite(gyro_norm_squared) ||
          gyro_norm_squared > 0.03f * 0.03f) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_NOT_STATIONARY);
        return true;
      }
      control::hip_floor::MeasuredCalibration calibration{};
      const control::hip_floor::Point left{cmd.arg_i16[1] * 0.001, cmd.arg_i16[0] * 0.001};
      const control::hip_floor::Point right{cmd.arg_i16[3] * 0.001, cmd.arg_i16[2] * 0.001};
      const bool solved = vertical_shin
          ? control::hip_floor::SolveVerticalShinOffsets(raw, hip_signs_, calibration)
          : control::hip_floor::SolveMeasuredOffsets(left, right, raw, hip_signs_, calibration);
      if (!solved) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      taskENTER_CRITICAL();
      if (!stop_gen_.Matches(gen) || disarm_cleanup_req_) {
        taskEXIT_CRITICAL();
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      if (apply) {
        hip_zero_offsets_ = calibration.offsets;
        MarkConfigModifiedLocked(false);
        deadman_gate_.Latch(CurrentCmdSeq(now_ms), true);
      }
      taskEXIT_CRITICAL();
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(
          cmd.seq, cmd.cmd_id, DS5_ACK_OK, encode_offsets_mrad(calibration.offsets));
      return true;
    }

    case DS5_ACT_SET_IDLE_HIP_POLL: {
      if (cmd.arg_u8 > 0x0FU || cmd.arg_i16[0] < 1 || cmd.arg_i16[0] > 30000 ||
          cmd.arg_i16[1] < 8 || cmd.arg_i16[1] > 1000 || cmd.arg_i16[2] || cmd.arg_i16[3] ||
          cmd.arg_f32[0] != 0.0f || cmd.arg_f32[1] != 0.0f || cmd.arg_f32[2] != 0.0f) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      if (!ctrl_mutex_ || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      const auto stamp = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
      if (FloorBusyLocked(stamp)) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      pending_clear_hip_mask_ = 0U;
      diagnostic_poll_mask_ = cmd.arg_u8;
      diagnostic_poll_interval_ms_ = static_cast<std::uint32_t>(cmd.arg_i16[1]);
      diagnostic_poll_until_ms_ = stamp + static_cast<std::uint32_t>(cmd.arg_i16[0]);
      deadman_gate_.Latch(CurrentCmdSeq(stamp), true);
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(
          cmd.seq, cmd.cmd_id, DS5_ACK_OK,
          {static_cast<std::int16_t>(cmd.arg_u8), cmd.arg_i16[0], cmd.arg_i16[1], 0});
      return true;
    }

    case DS5_ACT_CLEAR_HIP_ERROR: {
      if (cmd.arg_u8 >= control::kRlNumHips || cmd.arg_i16[0] || cmd.arg_i16[1] ||
          cmd.arg_i16[2] || cmd.arg_i16[3] || cmd.arg_f32[0] != 0.0f ||
          cmd.arg_f32[1] != 0.0f || cmd.arg_f32[2] != 0.0f) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      if (!ctrl_mutex_ || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (FloorBusyLocked(now_ms)) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      const auto k = cmd.arg_u8;
      std::array<bool, control::kRlNumHips> known{};
      std::array<std::uint8_t, control::kRlNumHips> buses{};
      std::array<bool, kCanBusCount> rx_seen{};
      for (std::size_t i = 0; i < known.size(); ++i) {
        known[i] = hip_slots_[i].bus_known.load(std::memory_order_acquire);
        buses[i] = hip_slots_[i].known_bus.load(std::memory_order_relaxed);
      }
      const auto route = drivers::ResolveHipPingBusMask(k, known, buses, rx_seen, false);
      // A silent hip can use a unique learned peer bus. Ambiguous routes fail.
      if (route == 0U || (route & (route - 1U)) != 0U ||
          std::none_of(known.begin(), known.end(), [](bool value) { return value; })) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_SENSOR_OFFLINE);
        return true;
      }
      const auto bus = static_cast<std::size_t>(__builtin_ctz(route));
      if (!can_[bus]) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      const auto fresh_ms = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
      pending_clear_bus_[k] = static_cast<std::uint8_t>(bus);
      pending_clear_ms_[k] = fresh_ms;
      pending_clear_hip_mask_ |= static_cast<std::uint8_t>(1U << k);
      RequestHipPing(false);
      deadman_gate_.Latch(CurrentCmdSeq(fresh_ms), true);
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(
          cmd.seq, cmd.cmd_id, DS5_ACK_OK,
          {static_cast<std::int16_t>(k), static_cast<std::int16_t>(hip_ids_[k]),
           static_cast<std::int16_t>(bus + 1U), 0});
      return true;
    }

    case DS5_ACT_EMERGENCY_STOP: {
      floor_estop_.store(true);
      DisarmAndStop();
      ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_OK);
      return true;
    }

    case DS5_ACT_PING_SENSORS: {
      // Legacy clients may still request 0x02. Return only existing feedback;
      // never schedule CAN frames or start a health-check window.
      const std::uint32_t mask = CollectOnlineMotorMask(now_ms);
      std::array<float, control::kRlNumHips> offs = hip_zero_offsets_;
      if (ctrl_mutex_ != nullptr && xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(5)) == pdTRUE) {
        offs = hip_zero_offsets_;
        xSemaphoreGive(ctrl_mutex_);
      }
      ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_OK,
                                                encode_offsets_mrad(offs), mask);
      return true;
    }

    case DS5_ACT_CALIBRATE_IMU: {
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (IsBusyForConfigMutationLocked()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      async_imu_seq_ = cmd.seq;
      async_imu_cmd_id_ = cmd.cmd_id;
      async_imu_ack_waiting_.store(true, std::memory_order_release);
      imu_recal_req_.store(true, std::memory_order_release);
      xSemaphoreGive(ctrl_mutex_);
      return false;  // 由 500 Hz 任务完成采样后通过 PollAsyncAck 返回
    }

    case DS5_ACT_SET_IMU_AXIS_MAP: {
      std::uint8_t ax[3]{};
      std::int8_t sg[3]{};
      if (!ds5_unpack_imu_axis_code(cmd.arg_u8, ax, sg)) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      drivers::ImuAxisMap candidate{};
      for (std::size_t i = 0; i < 3; ++i) {
        candidate.axis[i] = ax[i];
        candidate.sign[i] = static_cast<float>(sg[i]);
      }
      if (!candidate.Valid()) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (IsBusyForConfigMutationLocked()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      imu_axis_map_ = candidate;
      MarkConfigModifiedLocked(false);
      async_imu_seq_ = cmd.seq;
      async_imu_cmd_id_ = cmd.cmd_id;
      async_imu_ack_waiting_.store(true, std::memory_order_release);
      imu_recal_req_.store(true, std::memory_order_release);
      xSemaphoreGive(ctrl_mutex_);
      return false;
    }

    case DS5_ACT_ZERO_HIPS_NOMINAL: {
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (IsBusyForConfigMutationLocked()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      pending_hip_zero_gen_ = stop_gen_.Capture();
      pending_hip_zero_cfg_ver_ = config_version_;
      pending_hip_zero_seq_ = cmd.seq;
      pending_hip_zero_deadline_ms_ = now_ms + kPacedPingAckWaitMs;
      pending_hip_zero_capture_.store(true, std::memory_order_seq_cst);
      if (!stop_gen_.Matches(pending_hip_zero_gen_) ||
          disarm_cleanup_req_.load(std::memory_order_seq_cst)) {
        pending_hip_zero_capture_.store(false, std::memory_order_seq_cst);
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      xSemaphoreGive(ctrl_mutex_);
      RequestHipPing(true);
      return false;
    }

    case DS5_ACT_ZERO_HIPS_PRESET: {
      if (cmd.arg_u8 > 1U) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      const auto target_offs =
          (cmd.arg_u8 == 0U) ? kPresetHipZeroOffsets : std::array<float, 4>{0.0f, 0.0f, 0.0f, 0.0f};
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (IsBusyForConfigMutationLocked()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      hip_zero_offsets_ = target_offs;
      MarkConfigModifiedLocked(false);
      xSemaphoreGive(ctrl_mutex_);
      RequestHipPing(true);
      ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_OK,
                                                encode_offsets_mrad(target_offs));
      return true;
    }

    case DS5_ACT_SET_HIP_ZERO_CUSTOM: {
      std::array<float, control::kRlNumHips> custom{};
      for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
        const float v = static_cast<float>(cmd.arg_i16[k]) * 0.001f;
        if (v < -hip_range_.p_max || v > hip_range_.p_max) {
          ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
          return true;
        }
        custom[k] = v;
      }
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (IsBusyForConfigMutationLocked()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      hip_zero_offsets_ = custom;
      MarkConfigModifiedLocked(false);
      xSemaphoreGive(ctrl_mutex_);
      RequestHipPing(true);
      ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_OK,
                                                encode_offsets_mrad(custom));
      return true;
    }

    case DS5_ACT_SET_WHEEL_MAP: {
      const int l_id = cmd.arg_i16[0];
      const int r_id = cmd.arg_i16[1];
      const int l_s = cmd.arg_i16[2];
      const int r_s = cmd.arg_i16[3];
      if (l_id < 1 || l_id > 4 || r_id < 1 || r_id > 4 || l_id == r_id ||
          (l_s != 1 && l_s != -1) || (r_s != 1 && r_s != -1)) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (IsBusyForConfigMutationLocked()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      wheel_esc_ids_ = {static_cast<std::uint8_t>(l_id), static_cast<std::uint8_t>(r_id)};
      wheel_signs_ = {static_cast<float>(l_s), static_cast<float>(r_s)};
      for (auto& slot : wheel_slots_) slot.seen = false;
      MarkConfigModifiedLocked(false);
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(
          cmd.seq, cmd.cmd_id, DS5_ACK_OK,
          {static_cast<std::int16_t>(l_id), static_cast<std::int16_t>(r_id),
           static_cast<std::int16_t>(l_s), static_cast<std::int16_t>(r_s)});
      return true;
    }

    case DS5_ACT_SET_MODEL_AND_MIT: {
      const bool full = (cmd.arg_u8 & 0x01U) != 0U;
      const MitExecMode mit_target = ((cmd.arg_u8 & 0x02U) != 0U) ? MitExecMode::kPureTorque
                                                                  : MitExecMode::kImpedance;
      const bool lqr_route = (cmd.arg_u8 & 0x04U) != 0U;
      const bool legacy_direct = (cmd.arg_u8 & 0x08U) != 0U;
      control::StandupMode standup_target = control::StandupMode::kRlUnifiedHeadless;
      if (legacy_direct) {
        standup_target = control::StandupMode::kLegacyDirect;
      } else if (lqr_route) {
        standup_target =
            full ? control::StandupMode::kLqrToRlFull : control::StandupMode::kLqrHeadless;
      } else {
        standup_target =
            full ? control::StandupMode::kRlUnifiedFull : control::StandupMode::kRlUnifiedHeadless;
      }
      auto p = control::PresetRlChassisParams(standup_target);
      if (!policy_runner_.Ready(p.model_kind)) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (IsBusyForConfigMutationLocked()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      ApplyModelLocked(p);
      mit_exec_mode_ = mit_target;
      MarkConfigModifiedLocked(true);
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(
          cmd.seq, cmd.cmd_id, DS5_ACK_OK,
          {static_cast<std::int16_t>(p.model_kind), static_cast<std::int16_t>(mit_target),
           static_cast<std::int16_t>(standup_target), 0});
      return true;
    }

    case DS5_ACT_SET_STANDUP_MODE: {
      if (cmd.arg_u8 > static_cast<std::uint8_t>(control::StandupMode::kLegacyDirect)) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      const auto standup_target = static_cast<control::StandupMode>(cmd.arg_u8);
      auto p = control::PresetRlChassisParams(standup_target);
      if (!policy_runner_.Ready(p.model_kind)) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (IsBusyForConfigMutationLocked()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      ApplyModelLocked(p);
      MarkConfigModifiedLocked(true);
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(
          cmd.seq, cmd.cmd_id, DS5_ACK_OK,
          {static_cast<std::int16_t>(standup_target), static_cast<std::int16_t>(p.model_kind),
           0, 0});
      return true;
    }

    case DS5_ACT_SET_TORQUE_SCALE: {
      const float v = cmd.arg_f32[0];
      if (!std::isfinite(v) || v < 0.0f || v > 1.0f) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (IsBusyForConfigMutationLocked(true)) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      controller_.SetTorqueScale(v);
      MarkConfigModifiedLocked(true);
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(
          cmd.seq, cmd.cmd_id, DS5_ACK_OK,
          {static_cast<std::int16_t>(std::lround(v * 100.0f)), 0, 0, 0});
      return true;
    }

    case DS5_ACT_SET_TELEOP_LIMITS: {
      const float vx = cmd.arg_f32[0];
      const float wz = cmd.arg_f32[1];
      const float dz = cmd.arg_f32[2];
      if (!std::isfinite(vx) || !std::isfinite(wz) || !std::isfinite(dz) ||
          vx < 0.0f || vx > 2.5f || wz < 0.0f || wz > 5.0f || dz < 0.0f || dz > 0.06f) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (IsBusyForConfigMutationLocked(true)) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      teleop_max_vx_ = vx;
      teleop_max_wz_ = wz;
      teleop_max_dz_ = dz;
      MarkConfigModifiedLocked(false);
      xSemaphoreGive(ctrl_mutex_);
      ack_out = ds5_remote::Receiver::EncodeAck(
          cmd.seq, cmd.cmd_id, DS5_ACK_OK,
          {static_cast<std::int16_t>(std::lround(vx * 1000.0f)),
           static_cast<std::int16_t>(std::lround(wz * 1000.0f)),
           static_cast<std::int16_t>(std::lround(dz * 10000.0f)), 0});
      return true;
    }

    case DS5_ACT_ARM_TELEOP: {
      if (cmd.arg_u8 == 0U) {
        DisarmAndStop();
        floor_estop_.store(false);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_OK);
        return true;
      }
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      const std::uint32_t gen = stop_gen_.Capture();
      const std::uint32_t cfg_ver = config_version_;
      if (disable_tracker_.StopIncomplete()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id,
                                                  DS5_ACK_ERR_SENSOR_OFFLINE, {0, 0, 0, 0}, 0x200U);
        return true;
      }
      if (IsBusyForConfigMutationLocked()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      if (!imu_state_.online) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id,
                                                  DS5_ACK_ERR_SENSOR_OFFLINE, {0, 0, 0, 0}, 0x100U);
        return true;
      }
      if (!stop_gen_.Matches(gen) || disarm_cleanup_req_.load(std::memory_order_seq_cst) ||
          config_version_ != cfg_ver) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      const auto fault = StartFaultLocked(now_ms);
      if (fault != control::RlFault::kNone) {
        last_fault_ = fault;
        deadman_gate_.Latch(CurrentCmdSeq(now_ms), true);
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id,
            DS5_ACK_ERR_NOT_STATIONARY, {static_cast<std::int16_t>(fault), 0, 0, 0});
        return true;
      }
      bench_override_active_ = false;
      deadman_gate_.Latch(CurrentCmdSeq(now_ms), true);
      controller_.Reset();
      active_run_gen_ = gen;
      armed_.store(true, std::memory_order_seq_cst);
      if (!stop_gen_.Matches(gen) || disarm_cleanup_req_.load(std::memory_order_seq_cst)) {
        armed_.store(false, std::memory_order_seq_cst);
        bench_override_active_ = false;
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      xSemaphoreGive(ctrl_mutex_);
      RequestHipPing(true);
      ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_OK, {1, 0, 0, 0});
      return true;
    }

    case DS5_ACT_TIMED_RUN: {
      const int dur_ms = cmd.arg_i16[0];
      const float vx = cmd.arg_f32[0];
      const float wz = cmd.arg_f32[1];
      const float dz = cmd.arg_f32[2];
      if (dur_ms < 500 || dur_ms > 15000 || !std::isfinite(vx) || !std::isfinite(wz) ||
          !std::isfinite(dz)) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_INVALID_ARG);
        return true;
      }
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (disable_tracker_.StopIncomplete()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id,
                                                  DS5_ACK_ERR_SENSOR_OFFLINE, {0, 0, 0, 0}, 0x200U);
        return true;
      }
      if (IsBusyForConfigMutationLocked()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      if (!imu_state_.online) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id,
                                                  DS5_ACK_ERR_SENSOR_OFFLINE, {0, 0, 0, 0}, 0x100U);
        return true;
      }
      pending_timed_run_gen_ = stop_gen_.Capture();
      pending_timed_run_cfg_ver_ = config_version_;
      pending_timed_run_seq_ = cmd.seq;
      pending_timed_run_deadline_ms_ = now_ms + kPacedPingAckWaitMs;
      pending_timed_run_dur_ms_ = dur_ms;
      pending_timed_run_cmd_ = control::RlChassisCommand{vx, wz, dz, true};
      pending_timed_run_.store(true, std::memory_order_seq_cst);
      if (!stop_gen_.Matches(pending_timed_run_gen_) ||
          disarm_cleanup_req_.load(std::memory_order_seq_cst)) {
        pending_timed_run_.store(false, std::memory_order_seq_cst);
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      xSemaphoreGive(ctrl_mutex_);
      RequestHipPing(true);
      return false;
    }

    case DS5_ACT_RUN_BENCHMARK: {
      int iters = cmd.arg_i16[0];
      if (iters <= 0) iters = 50;
      if (iters < 10) iters = 10;
      if (iters > 200) iters = 200;
      if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      if (IsBusyForConfigMutationLocked()) {
        xSemaphoreGive(ctrl_mutex_);
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_ARMED);
        return true;
      }
      const PolicyBenchResult r = policy_runner_.Benchmark(
          controller_.Params().model_kind, static_cast<std::uint32_t>(iters));
      xSemaphoreGive(ctrl_mutex_);
      if (!r.ok) {
        ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
        return true;
      }
      const auto clamp_u15 = [](std::uint32_t v) -> std::int16_t {
        return static_cast<std::int16_t>(v > 32767U ? 32767U : v);
      };
      ack_out = ds5_remote::Receiver::EncodeAck(
          cmd.seq, cmd.cmd_id, DS5_ACK_OK,
          {clamp_u15(r.min_us), clamp_u15(r.avg_us), clamp_u15(r.max_us),
           static_cast<std::int16_t>(r.iterations)});
      return true;
    }

    default: {
      ack_out = ds5_remote::Receiver::EncodeAck(cmd.seq, cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
      return true;
    }
  }
}

Ds5FeedbackHint ChassisBalanceApp::GetDs5FeedbackHint(
    const ds5_remote::RemoteState& ds5_state) const {
  Ds5FeedbackHint h{};
  control::RlMode mode = control::RlMode::kDisabled;
  control::RlFault fault = control::RlFault::kNone;
  if (ctrl_mutex_ != nullptr && xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(2)) == pdTRUE) {
    mode = telemetry_.out.mode;
    fault = telemetry_.out.fault;
    xSemaphoreGive(ctrl_mutex_);
  }
  h.fault_code = static_cast<std::uint8_t>(fault);

  if (mode == control::RlMode::kFault) {
    h.r = 255;
    h.g = 20;
    h.b = 20;
  } else if (armed_.load(std::memory_order_relaxed)) {
    if (mode == control::RlMode::kActive || mode == control::RlMode::kSoftStart) {
      h.r = 0;
      h.g = 255;
      h.b = 80;
    } else {
      // 已解锁待命，等待按住 DS5 L1
      h.r = 255;
      h.g = 180;
      h.b = 0;
    }
  } else if (!ds5_state.online) {
    h.r = 255;
    h.g = 60;
    h.b = 0;
  } else {
    // 安全上锁 / 校准态：青蓝色
    h.r = 0;
    h.g = 180;
    h.b = 255;
  }
  return h;
}

void ChassisBalanceApp::PrintStatus() {
  using LibXR::STDIO;
  if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
    STDIO::Printf<"系统忙，无法原子读取状态\r\n">();
    return;
  }
  const TelemetrySnapshot t = telemetry_;
  const control::RlChassisParams params = controller_.Params();
  const MitExecMode mit_mode = mit_exec_mode_;
  const control::RlFault saved_last_fault = last_fault_;
  const char* prof_name = ActiveProfileName();
  const int prof_def_s = default_run_s_;
  const bool stop_inc = disable_tracker_.Active() || disable_tracker_.StopIncomplete();
  const std::uint32_t tx_fails = disable_tracker_.TxFailCount();
  const std::uint32_t act_tx_fails = active_tx_fail_count_;
  const std::uint32_t cfg_ver = config_version_;
  const auto start_fault = StartFaultLocked(static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds()));
  const unsigned rounds = start_window_.Rounds();
  const auto stable_ms = static_cast<unsigned>(controller_.StableSeconds() * 1000.f);
  const bool is_armed = armed_.load(std::memory_order_seq_cst);
  const auto hip_offs = hip_zero_offsets_;
  const auto hip_ids = hip_ids_;
  const auto hip_sgns = hip_signs_;
  const auto wheel_ids = wheel_esc_ids_;
  const auto wheel_sgns = wheel_signs_;
  const float wheel_ratio = wheel_gear_ratio_;
  const PolicyStats ps = policy_runner_.Stats(params.model_kind);
  xSemaphoreGive(ctrl_mutex_);

  const std::uint32_t now_ms = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  STDIO::Printf<"  startup=%s fresh_rounds=%u stable_ms=%u\r\n">(
      control::RlFaultName(start_fault), rounds, stable_ms);
  const auto kind = params.model_kind;
  const auto& nom = params.nom_hips;

  char scale_s[16], kp_s[16], kd_s[16], hip_lim_s[16], whl_lim_s[16];
  char upz_s[16], run_upz_s[16], to_s[16], delay_s[16];
  FmtFixed(scale_s, sizeof(scale_s), params.torque_scale, 2);
  FmtFixed(kp_s, sizeof(kp_s), params.hip_kp, 1);
  FmtFixed(kd_s, sizeof(kd_s), params.hip_kd, 2);
  FmtFixed(hip_lim_s, sizeof(hip_lim_s), params.hw_hip_torque_limit, 1);
  FmtFixed(whl_lim_s, sizeof(whl_lim_s), params.hw_wheel_torque_limit, 4);
  FmtFixed(upz_s, sizeof(upz_s), params.start_min_up_z, 3);
  FmtFixed(run_upz_s, sizeof(run_upz_s), params.run_min_up_z, 3);
  FmtFixed(to_s, sizeof(to_s), params.standup_timeout_s, 1);
  FmtFixed(delay_s, sizeof(delay_s), params.lqr_delay_s, 4);
  const unsigned stack_free_words =
      task_handle_ ? static_cast<unsigned>(uxTaskGetStackHighWaterMark(task_handle_)) : 0U;

  STDIO::Printf<"=== RL 底盘平衡状态 ===\r\n">();
  STDIO::Printf<"  模型: %s | 站起路由: %s | 档位: %s(%ds,v%lu) | init=%d | 推理: %lu次 (失败%lu) last=%luus max=%luus\r\n">(
      control::RlModelKindName(kind), control::StandupModeName(params.standup_mode), prof_name,
      prof_def_s, static_cast<unsigned long>(cfg_ver), ps.initialized ? 1 : 0,
      static_cast<unsigned long>(ps.run_count), static_cast<unsigned long>(ps.fail_count),
      static_cast<unsigned long>(ps.last_us), static_cast<unsigned long>(ps.max_us));
  STDIO::Printf<"  状态: armed=%d hw_en=%d mode=%s fault=%s last_fault=%s | MIT=%s scale=%s | loop=%luHz stack余=%uW\r\n">(
      is_armed ? 1 : 0, t.motors_hw_enabled ? 1 : 0,
      control::RlModeName(t.out.mode), control::RlFaultName(t.out.fault),
      control::RlFaultName(saved_last_fault),
      mit_mode == MitExecMode::kImpedance ? "imp(20kHz)" : "tau(纯力矩)", scale_s,
      static_cast<unsigned long>(t.loop_hz), stack_free_words);
  STDIO::Printf<"  调参: kp=%s kd=%s hip_lim=%sNm whl_lim=%sNm start_up_z=%s run_up_z=%s timeout=%ss lqr_delay=%ss | stop_inc=%d dis_tx=%lu act_tx=%lu\r\n">(
      kp_s, kd_s, hip_lim_s, whl_lim_s, upz_s, run_upz_s, to_s, delay_s, stop_inc ? 1 : 0,
      static_cast<unsigned long>(tx_fails), static_cast<unsigned long>(act_tx_fails));
  LibXR::Thread::Sleep(2);

  char r_s[16], p_s[16], y_s[16], ux_s[16], uy_s[16], uz_s[16], gx_s[16], gy_s[16], gz_s[16];
  FmtFixed(r_s, sizeof(r_s), t.imu.rpy.roll * kRadToDeg, 1);
  FmtFixed(p_s, sizeof(p_s), t.imu.rpy.pitch * kRadToDeg, 1);
  FmtFixed(y_s, sizeof(y_s), t.imu.rpy.yaw * kRadToDeg, 1);
  FmtFixed(ux_s, sizeof(ux_s), t.imu.up_in_body[0], 3);
  FmtFixed(uy_s, sizeof(uy_s), t.imu.up_in_body[1], 3);
  FmtFixed(uz_s, sizeof(uz_s), t.imu.up_in_body[2], 3);
  FmtFixed(gx_s, sizeof(gx_s), t.imu.gyro_body[0], 2);
  FmtFixed(gy_s, sizeof(gy_s), t.imu.gyro_body[1], 2);
  FmtFixed(gz_s, sizeof(gz_s), t.imu.gyro_body[2], 2);
  STDIO::Printf<"  IMU : online=%d (acc=0x%02X gyro=0x%02X) RPY=(%s, %s, %s)deg up=(%s, %s, %s) gyro=(%s, %s, %s)rad/s\r\n">(
      t.imu.online ? 1 : 0, t.imu.acc_chip_id, t.imu.gyro_chip_id, r_s, p_s, y_s, ux_s, uy_s,
      uz_s, gx_s, gy_s, gz_s);
  LibXR::Thread::Sleep(2);

  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    drivers::MitFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t bus = 0;
    const bool seen = ReadHipSnapshot(k, fb, ms, bus, cnt);
    const float sgn = hip_sgns[k] >= 0.0f ? 1.0f : -1.0f;
    const float q_mod = seen ? sgn * (fb.position - hip_offs[k]) : 0.0f;
    char pm_s[16], qm_s[16], nom_s[16], off_s[16], tau_s[16];
    FmtFixed(pm_s, sizeof(pm_s), fb.position, 3);
    FmtFixed(qm_s, sizeof(qm_s), q_mod, 3);
    FmtFixed(nom_s, sizeof(nom_s), nom[k], 3);
    FmtFixed(off_s, sizeof(off_s), hip_offs[k], 3);
    FmtFixed(tau_s, sizeof(tau_s), t.out.tau_hip[k], 2);
    if (seen) {
      STDIO::Printf<"  Hip[%s] ID=%u CAN%u age=%lums st=%u | p_mot=%s -> q=%s (nom=%s off=%s) cmd_tau=%sNm %dC\r\n">(
          kHipLabels[k], hip_ids[k], static_cast<unsigned>(bus + 1U),
          static_cast<unsigned long>(drivers::SafeElapsedMs(now_ms, ms)),
          static_cast<unsigned>(fb.state), pm_s, qm_s, nom_s, off_s, tau_s,
          static_cast<int>(fb.mos_temp));
    } else {
      STDIO::Printf<"  Hip[%s] ID=%u 未收到 0x006 反馈 (off=%s, nom=%s)\r\n">(
          kHipLabels[k], hip_ids[k], off_s, nom_s);
    }
    LibXR::Thread::Sleep(2);
  }

  for (std::size_t w = 0; w < control::kRlNumWheels; ++w) {
    drivers::DjiFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t bus = 0;
    const bool seen = ReadWheelSnapshot(w, fb, ms, bus, cnt);
    const float sgn = wheel_sgns[w] >= 0.0f ? 1.0f : -1.0f;
    const float dq =
        seen ? sgn * drivers::WheelRadPerSecFromRpm(fb.rpm, wheel_ratio) : 0.0f;
    char dq_s[16], tau_s[16];
    FmtFixed(dq_s, sizeof(dq_s), dq, 2);
    FmtFixed(tau_s, sizeof(tau_s), t.out.tau_wheel[w], 2);
    if (seen) {
      STDIO::Printf<"  Whl[%s] ESC=%u CAN%u age=%lums | rpm=%d (sgn=%d) -> dq=%srad/s cmd_tau=%sNm %uC\r\n">(
          kWheelLabels[w], wheel_ids[w], static_cast<unsigned>(bus + 1U),
          static_cast<unsigned long>(drivers::SafeElapsedMs(now_ms, ms)),
          static_cast<int>(fb.rpm), sgn >= 0.0f ? 1 : -1, dq_s, tau_s,
          static_cast<unsigned>(fb.temperature_c));
    } else {
      STDIO::Printf<"  Whl[%s] ESC=%u 未收到 0x20%u 反馈\r\n">(
          kWheelLabels[w], wheel_ids[w], wheel_ids[w]);
    }
    LibXR::Thread::Sleep(2);
  }

  char vx_s[16], wz_s[16], dz_s[16];
  FmtFixed(vx_s, sizeof(vx_s), t.cmd.vx, 2);
  FmtFixed(wz_s, sizeof(wz_s), t.cmd.wz, 2);
  FmtFixed(dz_s, sizeof(dz_s), t.cmd.dz, 3);
  STDIO::Printf<"  CMD : en=%d vx=%sm/s wz=%srad/s dz=%sm\r\n">(
      t.cmd.enabled ? 1 : 0, vx_s, wz_s, dz_s);
}

int ChassisBalanceApp::CmdBench(int argc, char** argv) {
  using LibXR::STDIO;
  int iters = (argc >= 3) ? std::atoi(argv[2]) : 100;
  if (iters < 1) iters = 1;
  if (iters > 1000) iters = 1000;

  const control::RlModelKind kinds[2] = {control::RlModelKind::kChassisOnly,
                                         control::RlModelKind::kFullVehicle};
  for (auto k : kinds) {
    PolicyBenchResult r{};
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(200)) != pdTRUE) {
      STDIO::Printf<"系统忙，无法运行推理基准测试\r\n">();
      return 1;
    }
    if (IsBusyForConfigMutationLocked()) {
      xSemaphoreGive(ctrl_mutex_);
      STDIO::Printf<"请先执行 rl stop 再运行推理基准测试\r\n">();
      return 1;
    }
    r = policy_runner_.Benchmark(k, static_cast<std::uint32_t>(iters));
    xSemaphoreGive(ctrl_mutex_);
    if (!r.ok) {
      STDIO::Printf<"  %s: 基准测试失败 (init=%d)\r\n">(
          control::RlModelKindName(k), policy_runner_.Ready(k) ? 1 : 0);
      return 1;
    }
    char a0[12], a1[12], a2[12], a3[12], a4[12], a5[12];
    FmtFixed(a0, sizeof(a0), r.sample_action[0], 3);
    FmtFixed(a1, sizeof(a1), r.sample_action[1], 3);
    FmtFixed(a2, sizeof(a2), r.sample_action[2], 3);
    FmtFixed(a3, sizeof(a3), r.sample_action[3], 3);
    FmtFixed(a4, sizeof(a4), r.sample_action[4], 3);
    FmtFixed(a5, sizeof(a5), r.sample_action[5], 3);
    STDIO::Printf<"  %s: %u次 | min=%uus avg=%uus max=%uus | action=[%s, %s, %s, %s, %s, %s]\r\n">(
        control::RlModelKindName(k), static_cast<unsigned>(r.iterations),
        static_cast<unsigned>(r.min_us), static_cast<unsigned>(r.avg_us),
        static_cast<unsigned>(r.max_us), a0, a1, a2, a3, a4, a5);
    LibXR::Thread::Sleep(2);
  }
  return 0;
}

int ChassisBalanceApp::CmdDiag(int argc, char** argv) {
  using LibXR::STDIO;
  int secs = (argc >= 3) ? std::atoi(argv[2]) : 5;
  if (secs < 1) secs = 1;
  if (secs > 30) secs = 30;

  STDIO::Printf<"开始只读传感器与极性诊断 %ds（仅读取已收到的反馈，不发 CAN 指令）：\r\n">(secs);
  STDIO::Printf<"  核对准则：水平直立 up_z≈+1.00；车头低头 pitch>0 且 up_x<0；左轮/右轮手推向前 dq_L>0, dq_R>0\r\n">();

  const std::uint32_t t0 = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  while (drivers::SafeElapsedMs(
             static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds()), t0) <
         static_cast<std::uint32_t>(secs * 1000)) {
    TelemetrySnapshot t{};
    if (!TryCopyTelemetry(t, 50U)) {
      STDIO::Printf<"  [busy] ctrl_mutex 超时，跳过本帧\r\n">();
      LibXR::Thread::Sleep(80);
      continue;
    }
    char p_s[12], r_s[12], ux_s[12], uz_s[12], q0[12], q1[12], q2[12], q3[12], wl[12], wr[12];
    FmtFixed(r_s, sizeof(r_s), t.imu.rpy.roll * kRadToDeg, 1);
    FmtFixed(p_s, sizeof(p_s), t.imu.rpy.pitch * kRadToDeg, 1);
    FmtFixed(ux_s, sizeof(ux_s), t.imu.up_in_body[0], 2);
    FmtFixed(uz_s, sizeof(uz_s), t.imu.up_in_body[2], 2);
    FmtFixed(q0, sizeof(q0), t.state.q_hip[0], 2);
    FmtFixed(q1, sizeof(q1), t.state.q_hip[1], 2);
    FmtFixed(q2, sizeof(q2), t.state.q_hip[2], 2);
    FmtFixed(q3, sizeof(q3), t.state.q_hip[3], 2);
    FmtFixed(wl, sizeof(wl), t.state.dq_wheel[0], 2);
    FmtFixed(wr, sizeof(wr), t.state.dq_wheel[1], 2);
    STDIO::Printf<"  R=%s P=%sdeg upX=%s upZ=%s | qHip=[%s,%s,%s,%s] | dqW=[%s,%s]\r\n">(
        r_s, p_s, ux_s, uz_s, q0, q1, q2, q3, wl, wr);
    LibXR::Thread::Sleep(80);
  }
  return 0;
}

int ChassisBalanceApp::CmdModel(int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 3) {
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，无法读取当前模型\r\n">();
      return 1;
    }
    const control::RlModelKind cur = controller_.Params().model_kind;
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"当前模型: %s (用法: rl model <chassis|full>)\r\n">(
        control::RlModelKindName(cur));
    return 0;
  }
  control::RlModelKind target = control::RlModelKind::kChassisOnly;
  const std::string_view arg(argv[2]);
  if (arg == "chassis" || arg == "125") {
    target = control::RlModelKind::kChassisOnly;
  } else if (arg == "full" || arg == "145") {
    target = control::RlModelKind::kFullVehicle;
  } else {
    STDIO::Printf<"未知模型 '%s'，可选 chassis 或 full\r\n">(argv[2]);
    return 1;
  }

  if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
    STDIO::Printf<"系统忙，切换策略模型失败\r\n">();
    return 1;
  }
  if (IsBusyForConfigMutationLocked()) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"请先执行 rl stop 并等待停机确认后再切换策略模型\r\n">();
    return 1;
  }
  auto p = control::PresetRlChassisParams(target);
  ApplyModelLocked(p);
  MarkConfigModifiedLocked(true);
  xSemaphoreGive(ctrl_mutex_);
  STDIO::Printf<"已切换为 %s\r\n">(control::RlModelKindName(target));
  return 0;
}

int ChassisBalanceApp::CmdMode(int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 3) {
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，无法读取当前站起模式\r\n">();
      return 1;
    }
    const control::StandupMode cur = controller_.Params().standup_mode;
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"当前站起模式: %s (用法: rl mode [rl_headless|lqr_headless|rl_full|lqr_full|direct])\r\n">(
        control::StandupModeName(cur));
    return 0;
  }
  const std::string_view m(argv[2]);
  control::StandupMode target = control::StandupMode::kRlUnifiedHeadless;
  if (m == "rl_headless") {
    target = control::StandupMode::kRlUnifiedHeadless;
  } else if (m == "lqr_headless") {
    target = control::StandupMode::kLqrHeadless;
  } else if (m == "rl_full") {
    target = control::StandupMode::kRlUnifiedFull;
  } else if (m == "lqr_full") {
    target = control::StandupMode::kLqrToRlFull;
  } else if (m == "direct") {
    target = control::StandupMode::kLegacyDirect;
  } else {
    STDIO::Printf<"未知模式 '%s'，可选 rl_headless|lqr_headless|rl_full|lqr_full|direct\r\n">(argv[2]);
    return 1;
  }

  auto p = control::PresetRlChassisParams(target);
  if (!policy_runner_.Ready(p.model_kind)) {
    STDIO::Printf<"目标模型 %s 未就绪\r\n">(control::RlModelKindName(p.model_kind));
    return 1;
  }
  if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
    STDIO::Printf<"系统忙，切换站起模式失败\r\n">();
    return 1;
  }
  if (IsBusyForConfigMutationLocked()) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"请先执行 rl stop 并等待停机确认后再切换站起模式\r\n">();
    return 1;
  }
  ApplyModelLocked(p);
  MarkConfigModifiedLocked(true);
  xSemaphoreGive(ctrl_mutex_);
  STDIO::Printf<"已切换站起模式: %s (模型=%s)\r\n">(
      control::StandupModeName(target), control::RlModelKindName(p.model_kind));
  return 0;
}

int ChassisBalanceApp::CmdProfile(int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 3) {
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，无法读取安全测试档位\r\n">();
      return 1;
    }
    const char* name = ActiveProfileName();
    const int def_s = default_run_s_;
    const control::RlChassisParams p = controller_.Params();
    xSemaphoreGive(ctrl_mutex_);
    char b0[16], b1[16], b2[16], b3[16], b4[16];
    FmtFixed(b0, sizeof(b0), p.torque_scale, 2);
    FmtFixed(b1, sizeof(b1), p.hw_hip_torque_limit, 1);
    FmtFixed(b2, sizeof(b2), p.hw_wheel_torque_limit, 4);
    FmtFixed(b3, sizeof(b3), p.start_min_up_z, 3);
    FmtFixed(b4, sizeof(b4), p.run_min_up_z, 3);
    STDIO::Printf<"当前安全测试档: %s (default_s=%d, mode=%s, scale=%s, hip_lim=%s, whl_lim=%s, start_up_z=%s, run_up_z=%s)\r\n">(
        name, def_s, control::StandupModeName(p.standup_mode), b0, b1, b2, b3, b4);
    STDIO::Printf<"可选档位: p0/dry6 | p1/probe6 | p2/stand6_safe | p3/stand8_std | p4/stand8_full | p5/lqr8_safe\r\n">();
    return 0;
  }

  const int idx = ParseSafeProfileIndex(argv[2]);
  if (idx < 0) {
    STDIO::Printf<"未知档位 '%s'，可选 p0..p5 或 dry6|probe6|stand6_safe|stand8_std|stand8_full|lqr8_safe\r\n">(argv[2]);
    return 1;
  }
  if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
    STDIO::Printf<"系统忙，切换安全档位失败\r\n">();
    return 1;
  }
  if (IsBusyForConfigMutationLocked()) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"请先执行 rl stop 并等待停机确认后再切换安全档位\r\n">();
    return 1;
  }
  ApplySafeProfileLocked(idx);
  const auto p = controller_.Params();
  const char* name = ActiveProfileName();
  const int def_s = default_run_s_;
  xSemaphoreGive(ctrl_mutex_);

  char b0[16], b1[16], b2[16], b3[16], b4[16];
  FmtFixed(b0, sizeof(b0), p.torque_scale, 2);
  FmtFixed(b1, sizeof(b1), p.hw_hip_torque_limit, 1);
  FmtFixed(b2, sizeof(b2), p.hw_wheel_torque_limit, 4);
  FmtFixed(b3, sizeof(b3), p.start_min_up_z, 3);
  FmtFixed(b4, sizeof(b4), p.run_min_up_z, 3);
  STDIO::Printf<"已加载安全档 p%d (%s): mode=%s MIT=tau default_s=%d scale=%s hip_lim=%s whl_lim=%s start_up_z=%s run_up_z=%s\r\n">(
      idx, name, control::StandupModeName(p.standup_mode), def_s, b0, b1, b2, b3, b4);
  return 0;
}

int ChassisBalanceApp::CmdTune(int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 3) {
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，无法读取 RL 调参\r\n">();
      return 1;
    }
    const control::RlChassisParams p = controller_.Params();
    const char* prof_name = ActiveProfileName();
    const int prof_def_s = default_run_s_;
    xSemaphoreGive(ctrl_mutex_);
    char b0[16], b1[16], b2[16], b3[16], b4[16];
    FmtFixed(b0, sizeof(b0), p.hip_kp, 2);
    FmtFixed(b1, sizeof(b1), p.hip_kd, 2);
    FmtFixed(b2, sizeof(b2), p.torque_scale, 2);
    FmtFixed(b3, sizeof(b3), p.hw_hip_torque_limit, 2);
    FmtFixed(b4, sizeof(b4), p.hw_wheel_torque_limit, 4);
    STDIO::Printf<"RL 调参 [%s,%ds]: kp=%s kd=%s scale=%s hip_lim=%s whl_lim=%s\r\n">(
        prof_name, prof_def_s, b0, b1, b2, b3, b4);
    FmtFixed(b0, sizeof(b0), p.start_min_up_z, 3);
    FmtFixed(b1, sizeof(b1), p.run_min_up_z, 3);
    FmtFixed(b2, sizeof(b2), p.standup_timeout_s, 2);
    FmtFixed(b3, sizeof(b3), p.lqr_delay_s, 4);
    FmtFixed(b4, sizeof(b4), p.hard_hip_angle_limit, 2);
    STDIO::Printf<"         start_min_up_z=%s run_min_up_z=%s standup_timeout_s=%s lqr_delay_s=%s hard_hip_angle_limit=%s\r\n">(
        b0, b1, b2, b3, b4);
    FmtFixed(b0, sizeof(b0), p.hard_pair_diff_min, 2);
    FmtFixed(b1, sizeof(b1), p.hard_pair_diff_max, 2);
    STDIO::Printf<"         hard_pair_diff_min=%s hard_pair_diff_max=%s\r\n">(b0, b1);
    return 0;
  }

  const std::string_view key(argv[2]);
  if (argc < 4) {
    STDIO::Printf<"用法: rl tune <kp|kd|scale|hip_lim|whl_lim|timeout|lqr_delay|start_up_z|run_up_z> <val>\r\n">();
    return 1;
  }

  char* end = nullptr;
  const float val = std::strtof(argv[3], &end);
  if (end == argv[3] || end == nullptr || *end != '\0' || !std::isfinite(val)) {
    STDIO::Printf<"无效数值 '%s'\r\n">(argv[3]);
    return 1;
  }

  float lo = 0.0f;
  float hi = 0.0f;
  int decimals = 2;
  if (key == "kp") {
    lo = 0.0f;
    hi = 300.0f;
  } else if (key == "kd") {
    lo = 0.0f;
    hi = 15.0f;
  } else if (key == "scale") {
    lo = 0.0f;
    hi = 1.0f;
  } else if (key == "hip_lim") {
    lo = 0.0f;
    hi = 18.0f;
  } else if (key == "whl_lim") {
    lo = 0.0f;
    hi = 4.1633f;
    decimals = 4;
  } else if (key == "timeout") {
    lo = 0.1f;
    hi = 30.0f;
  } else if (key == "lqr_delay") {
    lo = 0.0f;
    hi = 0.02f;
    decimals = 4;
  } else if (key == "start_up_z") {
    lo = 0.5f;
    hi = 1.0f;
    decimals = 3;
  } else if (key == "run_up_z") {
    lo = 0.5f;
    hi = 1.0f;
    decimals = 3;
  } else {
    STDIO::Printf<"未知参数 '%s'，可选 kp|kd|scale|hip_lim|whl_lim|timeout|lqr_delay|start_up_z|run_up_z\r\n">(argv[2]);
    return 1;
  }

  if (val < lo || val > hi) {
    char lo_s[16], hi_s[16];
    FmtFixed(lo_s, sizeof(lo_s), lo, decimals);
    FmtFixed(hi_s, sizeof(hi_s), hi, decimals);
    STDIO::Printf<"参数 %s 越界，允许范围 [%s, %s]\r\n">(argv[2], lo_s, hi_s);
    return 1;
  }

  if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
    STDIO::Printf<"系统忙，修改调参失败\r\n">();
    return 1;
  }
  if (IsBusyForConfigMutationLocked()) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"请先执行 rl stop 并等待停机确认后再修改调参\r\n">();
    return 1;
  }
  auto& p = controller_.MutableParams();
  if (key == "kp") p.hip_kp = val;
  else if (key == "kd") p.hip_kd = val;
  else if (key == "scale") p.torque_scale = val;
  else if (key == "hip_lim") p.hw_hip_torque_limit = val;
  else if (key == "whl_lim") p.hw_wheel_torque_limit = val;
  else if (key == "timeout") p.standup_timeout_s = val;
  else if (key == "lqr_delay") p.lqr_delay_s = val;
  else if (key == "start_up_z") p.start_min_up_z = val;
  else if (key == "run_up_z") p.run_min_up_z = val;
  controller_.Reset();
  MarkConfigModifiedLocked(true);
  xSemaphoreGive(ctrl_mutex_);

  char val_s[16];
  FmtFixed(val_s, sizeof(val_s), val, decimals);
  STDIO::Printf<"已更新 %s=%s\r\n">(argv[2], val_s);
  return 0;
}

// Only read one frozen frame per request, outside the 500 Hz output path.
// The binary record is emitted in little-endian hex for exact float round trips.
int ChassisBalanceApp::CmdTrace(int argc, char** argv) {
  using LibXR::STDIO;
  if (argc > 3) return 1;
  char* end = nullptr;
  const auto index = argc == 3 ? std::strtoul(argv[2], &end, 10) : 0UL;
  if (argc == 3 && (end == argv[2] || *end != '\0' || index >= kTraceFrames)) return 1;
  if (!ctrl_mutex_ || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(10)) != pdTRUE) return 1;
  const auto size = trace_index.Size();
  if (trace_running_ || armed_.load() || motors_hw_enabled_ || (argc == 3 && index >= size)) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"trace unavailable\r\n">();
    return 1;
  }
  ServoTrace frame{};
  if (argc == 3) frame = trace_data[trace_index.At(index)];
  xSemaphoreGive(ctrl_mutex_);
  if (argc == 2) {
    STDIO::Printf<"trace v1 frames=%u bytes=%u oldest=0\r\n">(size, static_cast<unsigned>(sizeof(frame)));
    for (unsigned i = 0; i < 4; ++i) {
      taskENTER_CRITICAL();
      const auto bad = hip_slots_[i].rejected;
      taskEXIT_CRITICAL();
      const auto& d = bad.bytes;
      STDIO::Printf<"reject %s n=%lu ms=%lu bus=%u dlc=%u %02X%02X%02X%02X%02X%02X%02X%02X\r\n">(
          kHipLabels[i], static_cast<unsigned long>(bad.count), static_cast<unsigned long>(bad.ms),
          bad.count ? bad.bus + 1U : 0U, static_cast<unsigned>(bad.dlc),
          d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
    }
    return 0;
  }
  const auto* bytes = reinterpret_cast<const unsigned char*>(&frame);
  static constexpr char digits[] = "0123456789ABCDEF";
  for (unsigned offset = 0; offset < sizeof(frame); offset += 32) {
    char hex[65]{};
    for (unsigned i = 0; i < 32 && offset + i < sizeof(frame); ++i) {
      hex[2*i] = digits[bytes[offset+i] >> 4];
      hex[2*i+1] = digits[bytes[offset+i] & 15];
    }
    STDIO::Printf<"T1 %lu %lu %u %s\r\n">(static_cast<unsigned long>(frame.tick), index, offset, hex);
  }
  return 0;
}

int ChassisBalanceApp::CmdDump() {
  using LibXR::STDIO;
  if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
    STDIO::Printf<"{\"error\":\"ctrl_mutex_busy\"}\r\n">();
    return 1;
  }
  const TelemetrySnapshot t = telemetry_;
  const control::RlChassisParams p = controller_.Params();
  const MitExecMode mit_mode = mit_exec_mode_;
  const control::RlFault saved_last_fault = last_fault_;
  const char* prof_name = ActiveProfileName();
  const int prof_def_s = default_run_s_;
  const bool stop_inc = disable_tracker_.Active() || disable_tracker_.StopIncomplete();
  const std::uint32_t tx_fails = disable_tracker_.TxFailCount();
  const std::uint32_t act_tx_fails = active_tx_fail_count_;
  const std::uint32_t cfg_ver = config_version_;
  const auto start_fault = StartFaultLocked(static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds()));
  const unsigned rounds = start_window_.Rounds();
  const auto stable_ms = static_cast<unsigned>(controller_.StableSeconds() * 1000.f);
  const bool is_armed = armed_.load(std::memory_order_seq_cst);
  const bool stopping = disable_tracker_.Active();
  const auto pending_hips = disable_tracker_.PendingHipMask();
  const bool estop = floor_estop_.load();
  const PolicyStats ps = policy_runner_.Stats(p.model_kind);
  xSemaphoreGive(ctrl_mutex_);

  const std::uint32_t now_ms = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());

  char b0[16], b1[16], b2[16], b3[16], b4[16], b5[16], b6[16];

  STDIO::Printf<"{\"uptime_ms\":%lu,\"standup_mode\":\"%s\",\"profile\":\"%s\",\"profile_default_s\":%d,\"rl_mode\":%u,\"rl_mode_name\":\"%s\",\"rl_fault\":%u,\"rl_fault_name\":\"%s\",\"last_fault\":\"%s\"">(
      static_cast<unsigned long>(now_ms), control::StandupModeName(p.standup_mode), prof_name,
      prof_def_s, static_cast<unsigned>(t.out.mode), control::RlModeName(t.out.mode),
      static_cast<unsigned>(t.out.fault), control::RlFaultName(t.out.fault),
      control::RlFaultName(saved_last_fault));
  STDIO::Printf<",\"armed\":%d,\"hw_enabled\":%d,\"imu_online\":%d,\"hips_online\":%d,\"wheels_online\":%d,\"full_model\":%d,\"mit_pure_torque\":%d,\"stop_incomplete\":%d,\"disable_tx_fails\":%lu">(
      is_armed ? 1 : 0, t.motors_hw_enabled ? 1 : 0,
      t.state.imu_online ? 1 : 0, t.state.hips_online ? 1 : 0, t.state.wheels_online ? 1 : 0,
      p.model_kind == control::RlModelKind::kFullVehicle ? 1 : 0,
      mit_mode == MitExecMode::kPureTorque ? 1 : 0, stop_inc ? 1 : 0,
      static_cast<unsigned long>(tx_fails));

  FmtFixed(b0, sizeof(b0), t.imu.rpy.roll * kRadToDeg, 2);
  FmtFixed(b1, sizeof(b1), t.imu.rpy.pitch * kRadToDeg, 2);
  FmtFixed(b2, sizeof(b2), t.imu.rpy.yaw * kRadToDeg, 2);
  FmtFixed(b3, sizeof(b3), t.imu.up_in_body[0], 4);
  FmtFixed(b4, sizeof(b4), t.imu.up_in_body[1], 4);
  FmtFixed(b5, sizeof(b5), t.imu.up_in_body[2], 4);
  STDIO::Printf<",\"roll_deg\":%s,\"pitch_deg\":%s,\"yaw_deg\":%s,\"up_x\":%s,\"up_y\":%s,\"up_z\":%s">(
      b0, b1, b2, b3, b4, b5);

  FmtFixed(b0, sizeof(b0), t.imu.gyro_body[0], 3);
  FmtFixed(b1, sizeof(b1), t.imu.gyro_body[1], 3);
  FmtFixed(b2, sizeof(b2), t.imu.gyro_body[2], 3);
  FmtFixed(b3, sizeof(b3), t.state.q_hip[0], 3);
  FmtFixed(b4, sizeof(b4), t.state.q_hip[1], 3);
  FmtFixed(b5, sizeof(b5), t.state.q_hip[2], 3);
  FmtFixed(b6, sizeof(b6), t.state.q_hip[3], 3);
  STDIO::Printf<",\"gyro_x_rad_s\":%s,\"gyro_y_rad_s\":%s,\"gyro_z_rad_s\":%s,\"q_hip_lf_rad\":%s,\"q_hip_lr_rad\":%s,\"q_hip_rf_rad\":%s,\"q_hip_rr_rad\":%s">(
      b0, b1, b2, b3, b4, b5, b6);

  FmtFixed(b0, sizeof(b0), t.out.tau_hip[0], 2);
  FmtFixed(b1, sizeof(b1), t.out.tau_hip[1], 2);
  FmtFixed(b2, sizeof(b2), t.out.tau_hip[2], 2);
  FmtFixed(b3, sizeof(b3), t.out.tau_hip[3], 2);
  FmtFixed(b4, sizeof(b4), t.state.dq_wheel[0], 2);
  FmtFixed(b5, sizeof(b5), t.state.dq_wheel[1], 2);
  STDIO::Printf<",\"tau_hip_lf_nm\":%s,\"tau_hip_lr_nm\":%s,\"tau_hip_rf_nm\":%s,\"tau_hip_rr_nm\":%s,\"dq_wheel_l_rad_s\":%s,\"dq_wheel_r_rad_s\":%s">(
      b0, b1, b2, b3, b4, b5);

  FmtFixed(b0, sizeof(b0), t.out.tau_wheel[0], 3);
  FmtFixed(b1, sizeof(b1), t.out.tau_wheel[1], 3);
  FmtFixed(b2, sizeof(b2), t.cmd.vx, 3);
  FmtFixed(b3, sizeof(b3), t.cmd.wz, 3);
  FmtFixed(b4, sizeof(b4), t.cmd.dz, 4);
  FmtFixed(b5, sizeof(b5), p.torque_scale, 2);
  STDIO::Printf<",\"tau_wheel_l_nm\":%s,\"tau_wheel_r_nm\":%s,\"cmd_vx_mps\":%s,\"cmd_wz_rad_s\":%s,\"cmd_dz_m\":%s,\"torque_scale\":%s">(
      b0, b1, b2, b3, b4, b5);

  FmtFixed(b0, sizeof(b0), p.hip_kp, 2);
  FmtFixed(b1, sizeof(b1), p.hip_kd, 2);
  FmtFixed(b2, sizeof(b2), p.hw_hip_torque_limit, 2);
  FmtFixed(b3, sizeof(b3), p.hw_wheel_torque_limit, 4);
  FmtFixed(b4, sizeof(b4), p.start_min_up_z, 3);
  FmtFixed(b5, sizeof(b5), p.run_min_up_z, 3);
  STDIO::Printf<",\"kp\":%s,\"kd\":%s,\"hip_lim\":%s,\"whl_lim\":%s,\"start_min_up_z\":%s,\"run_min_up_z\":%s">(
      b0, b1, b2, b3, b4, b5);

  STDIO::Printf<",\"stop_active\":%u,\"stop_pending_hips\":%u,\"estop_latched\":%u,\"stop_spacing_us\":%lu">(
      static_cast<unsigned>(stopping), static_cast<unsigned>(pending_hips),
      static_cast<unsigned>(estop), static_cast<unsigned long>(drivers::DisableRetryTracker::kSpacingUs));
  using G = control::StandupGuard;
  STDIO::Printf<",\"start_check\":\"%s\",\"fresh_rounds\":%u,\"stable_ms\":%u,\"dwell_ms\":%u,\"hip_idle_age_ms\":%u,\"run_age_ms\":%u">(
      control::RlFaultName(start_fault), rounds, stable_ms, static_cast<unsigned>(G::dwell_s * 1000.f),
      static_cast<unsigned>(kIdleAgeMs), static_cast<unsigned>(kRunAgeMs));
  FmtFixed(b0, sizeof(b0), G::swing_max);
  FmtFixed(b1, sizeof(b1), G::asymmetry_max);
  FmtFixed(b2, sizeof(b2), G::fold_min);
  FmtFixed(b3, sizeof(b3), G::nominal_max);
  FmtFixed(b4, sizeof(b4), G::crouch_min);
  FmtFixed(b5, sizeof(b5), G::fold_max);
  STDIO::Printf<",\"swing_max\":%s,\"asymmetry_max\":%s,\"fold_min\":%s,\"nominal_max\":%s,\"crouch_min\":%s,\"fold_max\":%s">(
      b0, b1, b2, b3, b4, b5);
  FmtFixed(b0, sizeof(b0), G::upright_z, 4);
  FmtFixed(b1, sizeof(b1), G::stand_error_max);
  FmtFixed(b2, sizeof(b2), G::gyro_max);
  FmtFixed(b3, sizeof(b3), G::hip_speed_max);
  FmtFixed(b4, sizeof(b4), G::wheel_speed_max);
  STDIO::Printf<",\"upright_z\":%s,\"stand_error_max\":%s,\"gyro_max\":%s,\"hip_speed_max\":%s,\"wheel_speed_max\":%s">(
      b0, b1, b2, b3, b4);
  FmtFixed(b0, sizeof(b0), p.standup_timeout_s, 2);
  FmtFixed(b1, sizeof(b1), p.lqr_delay_s, 4);
  FmtFixed(b2, sizeof(b2), p.hard_hip_angle_limit, 2);
  FmtFixed(b3, sizeof(b3), p.hard_pair_diff_min, 2);
  FmtFixed(b4, sizeof(b4), p.hard_pair_diff_max, 2);
  STDIO::Printf<",\"standup_timeout_s\":%s,\"lqr_delay_s\":%s,\"hard_hip_angle_limit\":%s,\"hard_pair_diff_min\":%s,\"hard_pair_diff_max\":%s,\"loop_hz\":%lu,\"infer_last_us\":%lu,\"infer_max_us\":%lu,\"active_tx_fails\":%lu,\"config_version\":%lu}\r\n">(
      b0, b1, b2, b3, b4, static_cast<unsigned long>(t.loop_hz),
      static_cast<unsigned long>(ps.last_us), static_cast<unsigned long>(ps.max_us),
      static_cast<unsigned long>(act_tx_fails), static_cast<unsigned long>(cfg_ver));
  return 0;
}

int ChassisBalanceApp::CmdZero(int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 3) {
    STDIO::Printf<"用法: rl zero <preset|nom|raw|floor [check|show]>\r\n">();
    return 1;
  }
  const std::string_view sub(argv[2]);
  if (sub == "measured") {
    if ((argc != 7 && argc != 8) ||
        (argc == 8 && std::string_view(argv[7]) != "apply")) {
      STDIO::Printf<"rl zero measured <left_x_mm> <left_z_mm> <right_x_mm> <right_z_mm> [apply]\r\n">();
      return 1;
    }
    ds5_app_cmd_frame_t command{};
    command.cmd_id = DS5_ACT_ZERO_HIPS_MEASURED;
    command.arg_u8 = argc == 8 ? 1U : 0U;
    for (std::size_t i = 0; i < 4; ++i) {
      char* end = nullptr;
      const long millimetres = std::strtol(argv[i + 3], &end, 10);
      if (end == argv[i + 3] || !end || *end != '\0' ||
          millimetres < -1000 || millimetres > 1000) {
        STDIO::Printf<"坐标须为 -1000..1000 的整数毫米，x向前、z向上，相对同侧髋轴\r\n">();
        return 1;
      }
      command.arg_i16[i] = static_cast<std::int16_t>(millimetres);
    }
    std::array<std::uint8_t, sizeof(ds5_ack_frame_t)> bytes{};
    const auto now = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
    HandleAppCommand(command, now, bytes);
    ds5_ack_frame_t ack{};
    std::memcpy(&ack, bytes.data(), sizeof(ack));
    STDIO::Printf<"measured %s status=%u detail=0x%08lx offsets=%d,%d,%d,%d mrad\r\n">(
        ack.status != DS5_ACK_OK ? "rejected" : (argc == 8 ? "applied in RAM" : "preview"), ack.status,
        static_cast<unsigned long>(ack.detail_u32), ack.result_i16[0], ack.result_i16[1],
        ack.result_i16[2], ack.result_i16[3]);
    return ack.status == DS5_ACK_OK ? 0 : 1;
  }
  if (sub == "floor") {
    ds5_app_cmd_frame_t cmd{};
    cmd.cmd_id = DS5_ACT_ZERO_HIPS_FLOOR;
    if (argc == 3) cmd.arg_u8 = 1;
    else if (argc == 4 && std::string_view(argv[3]) == "check") cmd.arg_u8 = 0;
    else if (argc == 4 && std::string_view(argv[3]) == "show") cmd.arg_u8 = 2;
    else {
      STDIO::Printf<"rl zero floor [check|show]\r\n">();
      return 1;
    }
    ds5_remote::floor::Ack bytes{};
    const auto now = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
    if (!StartFloor(cmd, now, true, bytes)) {
      while (!floor_cli_ready_.load(std::memory_order_acquire)) LibXR::Thread::Sleep(5);
      bytes = floor_cli_ack_;
      floor_cli_ready_.store(false, std::memory_order_release);
    }
    ds5_ack_frame_t ack{};
    std::memcpy(&ack, bytes.data(), sizeof(ack));
    STDIO::Printf<"floor status=%u detail=0x%08lx LF/LR/RF/RR=%d,%d,%d,%d mrad\r\n">(
        ack.status, static_cast<unsigned long>(ack.detail_u32), ack.result_i16[0],
        ack.result_i16[1], ack.result_i16[2], ack.result_i16[3]);
    return ack.status == DS5_ACK_OK ? 0 : 1;
  }
  if (sub == "preset") {
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，修改关节零点失败\r\n">();
      return 1;
    }
    if (IsBusyForConfigMutationLocked()) {
      xSemaphoreGive(ctrl_mutex_);
      STDIO::Printf<"请先执行 rl stop 并等待停机确认后再修改关节零点\r\n">();
      return 1;
    }
    hip_zero_offsets_ = kPresetHipZeroOffsets;
    MarkConfigModifiedLocked(false);
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"已恢复实车预设关节零点偏移\r\n">();
    return 0;
  }
  if (sub == "raw") {
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，修改关节零点失败\r\n">();
      return 1;
    }
    if (IsBusyForConfigMutationLocked()) {
      xSemaphoreGive(ctrl_mutex_);
      STDIO::Printf<"请先执行 rl stop 并等待停机确认后再修改关节零点\r\n">();
      return 1;
    }
    hip_zero_offsets_ = {0.0f, 0.0f, 0.0f, 0.0f};
    MarkConfigModifiedLocked(false);
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"已将关节零点偏移置为 0\r\n">();
    return 0;
  }
  if (sub == "nom") {
    PrepScope prep_guard(active_prep_count_);
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，写入关节零点失败\r\n">();
      return 1;
    }
    if (IsBusyForConfigMutationLocked()) {
      xSemaphoreGive(ctrl_mutex_);
      STDIO::Printf<"请先执行 rl stop 并等待停机确认后再修改关节零点\r\n">();
      return 1;
    }
    prep_guard.AcquireLocked();
    const std::uint32_t gen = stop_gen_.Capture();
    const std::uint32_t cfg_ver = config_version_;
    xSemaphoreGive(ctrl_mutex_);

    RequestHipPing(true);
    LibXR::Thread::Sleep(kPacedPingAckWaitMs);

    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，写入关节零点失败\r\n">();
      return 1;
    }
    if (!stop_gen_.Matches(gen) || disarm_cleanup_req_.load(std::memory_order_seq_cst) ||
        config_version_ != cfg_ver || armed_.load(std::memory_order_seq_cst) ||
        bench_override_active_ || pending_timed_run_.load(std::memory_order_seq_cst) ||
        pending_hip_zero_capture_.load(std::memory_order_seq_cst) || disable_tracker_.Active() ||
        disable_tracker_.StopIncomplete() || (active_prep_count_.load(std::memory_order_seq_cst) > 1U)) {
      xSemaphoreGive(ctrl_mutex_);
      STDIO::Printf<"操作已被 rl stop 中断或配置变更，拒绝写入关节零点\r\n">();
      return 1;
    }
    const std::uint32_t now_ms = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
    std::array<float, control::kRlNumHips> new_offsets{};
    const auto nom = controller_.Params().nom_hips;
    for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
      drivers::MitFeedback fb{};
      std::uint32_t ms = 0, cnt = 0;
      std::uint8_t bus = 0;
      if (!ReadHipSnapshot(k, fb, ms, bus, cnt) ||
          drivers::SafeElapsedMs(now_ms, ms) > 100U) {
        xSemaphoreGive(ctrl_mutex_);
        STDIO::Printf<"失败: Hip[%s] ID=%u 无实时反馈，拒绝写入零点\r\n">(
            kHipLabels[k], hip_ids_[k]);
        return 1;
      }
      const float sgn = hip_signs_[k] >= 0.0f ? 1.0f : -1.0f;
      new_offsets[k] = fb.position - sgn * nom[k];
    }
    if (!stop_gen_.Matches(gen) || disarm_cleanup_req_.load(std::memory_order_seq_cst) ||
        config_version_ != cfg_ver) {
      xSemaphoreGive(ctrl_mutex_);
      STDIO::Printf<"操作已被 rl stop 中断，拒绝写入关节零点\r\n">();
      return 1;
    }
    hip_zero_offsets_ = new_offsets;
    MarkConfigModifiedLocked(false);
    xSemaphoreGive(ctrl_mutex_);
    char o0[16], o1[16], o2[16], o3[16];
    FmtFixed(o0, sizeof(o0), new_offsets[0], 3);
    FmtFixed(o1, sizeof(o1), new_offsets[1], 3);
    FmtFixed(o2, sizeof(o2), new_offsets[2], 3);
    FmtFixed(o3, sizeof(o3), new_offsets[3], 3);
    STDIO::Printf<"已按当前站立姿态捕获名义零点: off=[%s, %s, %s, %s] rad\r\n">(o0, o1, o2, o3);
    return 0;
  }
  STDIO::Printf<"用法: rl zero <preset|nom|raw|floor [check|show]>\r\n">();
  return 1;
}

int ChassisBalanceApp::CmdScale(int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 3) {
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，无法读取安全力矩增益\r\n">();
      return 1;
    }
    const float cur_scale = controller_.TorqueScale();
    xSemaphoreGive(ctrl_mutex_);
    char s[16];
    FmtFixed(s, sizeof(s), cur_scale, 2);
    STDIO::Printf<"当前安全力矩增益 scale=%s (用法: rl scale <0.0..1.0>)\r\n">(s);
    return 0;
  }
  char* end = nullptr;
  const float v = std::strtof(argv[2], &end);
  if (end == argv[2] || end == nullptr || *end != '\0' || !std::isfinite(v) ||
      v < 0.0f || v > 1.0f) {
    STDIO::Printf<"参数越界，范围 0.0 .. 1.0\r\n">();
    return 1;
  }
  if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
    STDIO::Printf<"系统忙，修改安全力矩增益失败\r\n">();
    return 1;
  }
  if (IsBusyForConfigMutationLocked()) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"请先执行 rl stop 并等待停机确认后再修改安全力矩增益\r\n">();
    return 1;
  }
  controller_.SetTorqueScale(v);
  MarkConfigModifiedLocked(true);
  xSemaphoreGive(ctrl_mutex_);
  char s[16];
  FmtFixed(s, sizeof(s), v, 2);
  STDIO::Printf<"已设置安全力矩增益 scale=%s\r\n">(s);
  return 0;
}

int ChassisBalanceApp::CmdMitMode(int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 3) {
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，无法读取 MIT 模式\r\n">();
      return 1;
    }
    const MitExecMode cur = mit_exec_mode_;
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"当前 MIT 模式: %s (用法: rl mit <imp|tau>)\r\n">(
        cur == MitExecMode::kImpedance ? "imp" : "tau");
    return 0;
  }
  const std::string_view m(argv[2]);
  MitExecMode target = MitExecMode::kPureTorque;
  if (m == "imp") {
    target = MitExecMode::kImpedance;
  } else if (m == "tau") {
    target = MitExecMode::kPureTorque;
  } else {
    STDIO::Printf<"用法: rl mit <imp|tau>\r\n">();
    return 1;
  }
  if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
    STDIO::Printf<"系统忙，切换 MIT 模式失败\r\n">();
    return 1;
  }
  if (IsBusyForConfigMutationLocked()) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"请先执行 rl stop 并等待停机确认后再切换 MIT 执行模式\r\n">();
    return 1;
  }
  mit_exec_mode_ = target;
  MarkConfigModifiedLocked(true);
  xSemaphoreGive(ctrl_mutex_);
  STDIO::Printf<"已切换 MIT 模式为 %s\r\n">(argv[2]);
  return 0;
}

int ChassisBalanceApp::CmdWheelMap(int argc, char** argv) {
  using LibXR::STDIO;
  if (argc != 6) {
    STDIO::Printf<"用法: rl wheelmap <左ESC 1..4> <右ESC 1..4> <左符号 1|-1> <右符号 1|-1>\r\n">();
    return 1;
  }
  const int l_id = std::atoi(argv[2]);
  const int r_id = std::atoi(argv[3]);
  const int l_s = std::atoi(argv[4]);
  const int r_s = std::atoi(argv[5]);
  if (l_id < 1 || l_id > 4 || r_id < 1 || r_id > 4 || l_id == r_id ||
      (l_s != 1 && l_s != -1) || (r_s != 1 && r_s != -1)) {
    STDIO::Printf<"参数无效\r\n">();
    return 1;
  }
  if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
    STDIO::Printf<"系统忙，更新轮映射失败\r\n">();
    return 1;
  }
  if (IsBusyForConfigMutationLocked()) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"请先执行 rl stop 并等待停机确认后再修改轮电机映射\r\n">();
    return 1;
  }
  wheel_esc_ids_ = {static_cast<std::uint8_t>(l_id), static_cast<std::uint8_t>(r_id)};
  wheel_signs_ = {static_cast<float>(l_s), static_cast<float>(r_s)};
  for (auto& slot : wheel_slots_) slot.seen = false;
  MarkConfigModifiedLocked(false);
  xSemaphoreGive(ctrl_mutex_);
  STDIO::Printf<"已更新轮映射: L=ESC%d(%+d), R=ESC%d(%+d)\r\n">(l_id, l_s, r_id, r_s);
  return 0;
}

int ChassisBalanceApp::CmdImuMap(int argc, char** argv) {
  using LibXR::STDIO;
  if (argc != 8) {
    STDIO::Printf<"用法: rl imumap <ax 0..2> <ay 0..2> <az 0..2> <sx 1|-1> <sy 1|-1> <sz 1|-1>\r\n">();
    return 1;
  }
  drivers::ImuAxisMap candidate{};
  for (int i = 0; i < 3; ++i) {
    const int ax = std::atoi(argv[2 + i]);
    const int sg = std::atoi(argv[5 + i]);
    if (ax < 0 || ax > 2 || (sg != 1 && sg != -1)) {
      STDIO::Printf<"参数无效\r\n">();
      return 1;
    }
    candidate.axis[static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(ax);
    candidate.sign[static_cast<std::size_t>(i)] = static_cast<float>(sg);
  }
  if (!candidate.Valid()) {
    STDIO::Printf<"轴索引必须为 {0,1,2} 的无重复置换\r\n">();
    return 1;
  }
  if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
    STDIO::Printf<"系统忙，更新 IMU 轴映射失败\r\n">();
    return 1;
  }
  if (IsBusyForConfigMutationLocked()) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"请先执行 rl stop 并等待停机确认后再修改 IMU 轴映射\r\n">();
    return 1;
  }
  imu_axis_map_ = candidate;
  imu_recal_req_.store(true, std::memory_order_release);
  MarkConfigModifiedLocked(false);
  xSemaphoreGive(ctrl_mutex_);
  LibXR::Thread::Sleep(250);
  STDIO::Printf<"已更新 IMU 轴映射并重新初始化水平姿态\r\n">();
  return 0;
}

int ChassisBalanceApp::CmdRunTimed(int argc, char** argv) {
  using LibXR::STDIO;
  int secs = 0;
  if (argc >= 3) {
    secs = std::atoi(argv[2]);
    if (secs < 1 || secs > 30) {
      STDIO::Printf<"运行秒数范围 1..30 (用法: rl run [秒 1..30] [vx m/s] [wz rad/s] [dz m])\r\n">();
      return 1;
    }
  }
  const float vx = (argc >= 4) ? static_cast<float>(std::atof(argv[3])) : 0.0f;
  const float wz = (argc >= 5) ? static_cast<float>(std::atof(argv[4])) : 0.0f;
  const float dz = (argc >= 6) ? static_cast<float>(std::atof(argv[5])) : 0.0f;

  PrepScope prep_guard(active_prep_count_);
  if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
    STDIO::Printf<"系统忙，启动 RL 定时运行失败\r\n">();
    return 1;
  }
  if (disable_tracker_.StopIncomplete()) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"拒绝启动: 上次停机未确认完成 (stop_incomplete=1)，请先执行 rl stop\r\n">();
    return 1;
  }
  if (IsBusyForConfigMutationLocked()) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"拒绝启动: 当前已处于解锁运行或停机确认态，请先执行 rl stop\r\n">();
    return 1;
  }
  if (argc < 3) {
    secs = default_run_s_;
  }
  if (secs < 1 || secs > 30) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"运行秒数范围 1..30 (用法: rl run [秒 1..30] [vx m/s] [wz rad/s] [dz m])\r\n">();
    return 1;
  }
  prep_guard.AcquireLocked();
  const std::uint32_t gen = stop_gen_.Capture();
  const std::uint32_t cfg_ver = config_version_;
  xSemaphoreGive(ctrl_mutex_);

  // 启动前先用分拍零增益查询确认 IMU、4 路关节与双轮全部在线
  RequestHipPing(true);
  LibXR::Thread::Sleep(kPacedPingAckWaitMs);

  // 清空终端输入残留，以便运行期间任意按键可立即触发 20ms 急停
  if (STDIO::read_ != nullptr) {
    while (STDIO::read_->Size() > 0U) {
      std::uint8_t discard[32];
      const std::size_t avail = STDIO::read_->Size();
      const std::size_t n = avail < sizeof(discard) ? avail : sizeof(discard);
      static LibXR::ReadOperation op_discard;
      if ((*STDIO::read_)({discard, n}, op_discard, false) != LibXR::ErrorCode::OK) break;
    }
  }

  if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
    STDIO::Printf<"系统忙，启动 RL 定时运行失败\r\n">();
    return 1;
  }
  if (!stop_gen_.Matches(gen) || disarm_cleanup_req_.load(std::memory_order_seq_cst) ||
      config_version_ != cfg_ver || armed_.load(std::memory_order_seq_cst) ||
      bench_override_active_ || pending_timed_run_.load(std::memory_order_seq_cst) ||
      pending_hip_zero_capture_.load(std::memory_order_seq_cst) || disable_tracker_.Active() ||
      disable_tracker_.StopIncomplete() || (active_prep_count_.load(std::memory_order_seq_cst) > 1U)) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"拒绝启动: 等待期间收到 rl stop、停机未确认或配置已变更，请重试\r\n">();
    return 1;
  }
  if (!imu_state_.online) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"拒绝启动: BMI088 IMU 离线\r\n">();
    return 1;
  }
  const std::uint32_t t0 = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  for (std::size_t k = 0; k < control::kRlNumHips; ++k) {
    drivers::MitFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t bus = 0;
    if (!ReadHipSnapshot(k, fb, ms, bus, cnt) ||
        drivers::SafeElapsedMs(t0, ms) > kMotorTimeoutMs) {
      xSemaphoreGive(ctrl_mutex_);
      STDIO::Printf<"拒绝启动: Hip[%s] ID=%u 无反馈\r\n">(kHipLabels[k], hip_ids_[k]);
      return 1;
    }
  }
  for (std::size_t w = 0; w < control::kRlNumWheels; ++w) {
    drivers::DjiFeedback fb{};
    std::uint32_t ms = 0, cnt = 0;
    std::uint8_t bus = 0;
    if (!ReadWheelSnapshot(w, fb, ms, bus, cnt) ||
        drivers::SafeElapsedMs(t0, ms) > kMotorTimeoutMs) {
      xSemaphoreGive(ctrl_mutex_);
      STDIO::Printf<"拒绝启动: Whl[%s] ESC=%u 无反馈\r\n">(kWheelLabels[w], wheel_esc_ids_[w]);
      return 1;
    }
  }
  if (!stop_gen_.Matches(gen) || disarm_cleanup_req_.load(std::memory_order_seq_cst) ||
      config_version_ != cfg_ver) {
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"拒绝启动: 等待期间收到 rl stop 或配置变更，请重试\r\n">();
    return 1;
  }
  const auto fault = StartFaultLocked(t0);
  if (fault != control::RlFault::kNone) {
    last_fault_ = fault;
    deadman_gate_.Latch(CurrentCmdSeq(t0), true);
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"启动检查失败 %s\r\n">(control::RlFaultName(fault));
    return 1;
  }
  controller_.Reset();
  bench_cmd_ = control::RlChassisCommand{vx, wz, dz, true};
  bench_end_ms_ = t0 + static_cast<std::uint32_t>(secs * 1000);
  active_run_gen_ = gen;
  bench_override_active_ = true;
  armed_.store(true, std::memory_order_seq_cst);
  if (!stop_gen_.Matches(gen) || disarm_cleanup_req_.load(std::memory_order_seq_cst)) {
    armed_.store(false, std::memory_order_seq_cst);
    bench_override_active_ = false;
    xSemaphoreGive(ctrl_mutex_);
    STDIO::Printf<"拒绝启动: 提交期间收到 rl stop，已回滚\r\n">();
    return 1;
  }
  const auto active_model = controller_.Params().model_kind;
  xSemaphoreGive(ctrl_mutex_);

  STDIO::Printf<"RL 定时平衡运行启动 (%ds, 模型=%s, 任意键立即急停)...\r\n">(
      secs, control::RlModelKindName(active_model));

  int rc = 0;
  int sub_ticks = 0;
  while (armed_.load(std::memory_order_seq_cst)) {
    LibXR::Thread::Sleep(20);
    if (STDIO::read_ != nullptr && STDIO::read_->Size() > 0U) {
      while (STDIO::read_->Size() > 0U) {
        std::uint8_t discard[32];
        const std::size_t avail = STDIO::read_->Size();
        const std::size_t n = avail < sizeof(discard) ? avail : sizeof(discard);
        static LibXR::ReadOperation op_abort;
        if ((*STDIO::read_)({discard, n}, op_abort, false) != LibXR::ErrorCode::OK) break;
      }
      DisarmAndStop();
      STDIO::Printf<"检测到终端按键输入，已立即急停！\r\n">();
      rc = 1;
      break;
    }

    ++sub_ticks;
    if (sub_ticks < 10 && armed_.load(std::memory_order_seq_cst)) {
      continue;
    }
    sub_ticks = 0;

    TelemetrySnapshot t{};
    if (!TryCopyTelemetry(t, 20U)) {
      continue;
    }
    char p_s[12], r_s[12], wl[12], wr[12], tl[12], tr[12];
    FmtFixed(r_s, sizeof(r_s), t.imu.rpy.roll * kRadToDeg, 1);
    FmtFixed(p_s, sizeof(p_s), t.imu.rpy.pitch * kRadToDeg, 1);
    FmtFixed(wl, sizeof(wl), t.state.dq_wheel[0], 1);
    FmtFixed(wr, sizeof(wr), t.state.dq_wheel[1], 1);
    FmtFixed(tl, sizeof(tl), t.out.tau_wheel[0], 2);
    FmtFixed(tr, sizeof(tr), t.out.tau_wheel[1], 2);
    STDIO::Printf<"  [%s] R=%s P=%sdeg | dqW=(%s,%s) tauW=(%s,%s)Nm | infer=%luus\r\n">(
        control::RlModeName(t.out.mode), r_s, p_s, wl, wr, tl, tr,
        static_cast<unsigned long>(policy_runner_.Stats(active_model).last_us));
    if (t.out.mode == control::RlMode::kFault) {
      STDIO::Printf<"触发保护中止: fault=%s\r\n">(control::RlFaultName(t.out.fault));
      rc = 1;
      break;
    }
  }

  DisarmAndStop();
  if (xSemaphoreTake(ctrl_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) return 1;
  const auto stop_fault = last_fault_;
  const bool incomplete = disable_tracker_.Active() || disable_tracker_.StopIncomplete();
  xSemaphoreGive(ctrl_mutex_);
  STDIO::Printf<"定时运行结束，停机原因 %s，停机发送未完成 %u\r\n">(
      control::RlFaultName(stop_fault), static_cast<unsigned>(incomplete));
  if (stop_fault != control::RlFault::kNone || incomplete) return 1;
  return rc;
}

int ChassisBalanceApp::CliCommand(ChassisBalanceApp* app, int argc, char** argv) {
  using LibXR::STDIO;
  if (app == nullptr) return 1;

  if (argc < 2 || std::string_view(argv[1]) == "status") {
    app->PrintStatus();
    return 0;
  }

  const std::string_view sub(argv[1]);
  if (sub == "stop" || sub == "disarm") {
    app->DisarmAndStop();
    app->floor_estop_.store(false);
    STDIO::Printf<"RL 已紧急停机并锁定为零力矩失能态\r\n">();
    return 0;
  }
  if (sub == "arm") {
    PrepScope prep_guard(app->active_prep_count_);
    if (app->ctrl_mutex_ == nullptr ||
        xSemaphoreTake(app->ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，RL 解锁失败\r\n">();
      return 1;
    }
    if (app->disable_tracker_.StopIncomplete()) {
      xSemaphoreGive(app->ctrl_mutex_);
      STDIO::Printf<"拒绝解锁: 上次停机未确认完成 (stop_incomplete=1)，请先执行 rl stop\r\n">();
      return 1;
    }
    if (app->IsBusyForConfigMutationLocked()) {
      xSemaphoreGive(app->ctrl_mutex_);
      STDIO::Printf<"当前已处于解锁或停机确认态，如需重解锁请先执行 rl stop\r\n">();
      return 1;
    }
    if (!app->imu_state_.online) {
      xSemaphoreGive(app->ctrl_mutex_);
      STDIO::Printf<"拒绝解锁: BMI088 IMU 离线\r\n">();
      return 1;
    }
    prep_guard.AcquireLocked();
    const std::uint32_t gen = app->stop_gen_.Capture();
    const std::uint32_t cfg_ver = app->config_version_;
    xSemaphoreGive(app->ctrl_mutex_);

    app->RequestHipPing(true);
    LibXR::Thread::Sleep(kPacedPingAckWaitMs);

    if (app->ctrl_mutex_ == nullptr ||
        xSemaphoreTake(app->ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，RL 解锁失败\r\n">();
      return 1;
    }
    if (!app->stop_gen_.Matches(gen) || app->disarm_cleanup_req_.load(std::memory_order_seq_cst) ||
        app->config_version_ != cfg_ver || app->armed_.load(std::memory_order_seq_cst) ||
        app->bench_override_active_ || app->pending_timed_run_.load(std::memory_order_seq_cst) ||
        app->pending_hip_zero_capture_.load(std::memory_order_seq_cst) ||
        app->disable_tracker_.Active() || app->disable_tracker_.StopIncomplete() ||
        (app->active_prep_count_.load(std::memory_order_seq_cst) > 1U)) {
      xSemaphoreGive(app->ctrl_mutex_);
      STDIO::Printf<"拒绝解锁: 等待期间收到 rl stop、停机未确认或配置已变更，请先执行 rl stop\r\n">();
      return 1;
    }
    if (!app->imu_state_.online) {
      xSemaphoreGive(app->ctrl_mutex_);
      STDIO::Printf<"拒绝解锁: BMI088 IMU 离线\r\n">();
      return 1;
    }
    const std::uint32_t now_ms = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
    const auto fault = app->StartFaultLocked(now_ms);
    if (fault != control::RlFault::kNone) {
      app->last_fault_ = fault;
      app->deadman_gate_.Latch(app->CurrentCmdSeq(now_ms), true);
      xSemaphoreGive(app->ctrl_mutex_);
      STDIO::Printf<"启动检查失败 %s\r\n">(control::RlFaultName(fault));
      return 1;
    }
    app->bench_override_active_ = false;
    app->deadman_gate_.Latch(app->CurrentCmdSeq(now_ms), true);
    app->controller_.Reset();
    app->active_run_gen_ = gen;
    app->armed_.store(true, std::memory_order_seq_cst);
    if (!app->stop_gen_.Matches(gen) || app->disarm_cleanup_req_.load(std::memory_order_seq_cst)) {
      app->armed_.store(false, std::memory_order_seq_cst);
      app->bench_override_active_ = false;
      xSemaphoreGive(app->ctrl_mutex_);
      STDIO::Printf<"拒绝解锁: 提交期间收到 rl stop，已回滚\r\n">();
      return 1;
    }
    xSemaphoreGive(app->ctrl_mutex_);
    STDIO::Printf<"RL 已解锁待命：按住 DS5 L1 使能平衡（左杆前后=vx，右杆左右=wz，R2/L2=高度），松开 L1 或 rl stop 立即零力矩\r\n">();
    return 0;
  }
  if (sub == "ping") {
    app->PrintStatus();
    return 0;
  }
  if (sub == "bench") return app->CmdBench(argc, argv);
  if (sub == "diag") return app->CmdDiag(argc, argv);
  if (sub == "trace") return app->CmdTrace(argc, argv);
  if (sub == "dump") return app->CmdDump();
  if (sub == "model") return app->CmdModel(argc, argv);
  if (sub == "mode") return app->CmdMode(argc, argv);
  if (sub == "profile") return app->CmdProfile(argc, argv);
  if (sub == "tune") return app->CmdTune(argc, argv);
  if (sub == "zero") return app->CmdZero(argc, argv);
  if (sub == "scale") return app->CmdScale(argc, argv);
  if (sub == "mit") return app->CmdMitMode(argc, argv);
  if (sub == "wheelmap") return app->CmdWheelMap(argc, argv);
  if (sub == "imumap") return app->CmdImuMap(argc, argv);
  if (sub == "run") return app->CmdRunTimed(argc, argv);
  if (sub == "cal") {
    if (app->ctrl_mutex_ == nullptr ||
        xSemaphoreTake(app->ctrl_mutex_, pdMS_TO_TICKS(50)) != pdTRUE) {
      STDIO::Printf<"系统忙，IMU 校准失败\r\n">();
      return 1;
    }
    if (app->IsBusyForConfigMutationLocked()) {
      xSemaphoreGive(app->ctrl_mutex_);
      STDIO::Printf<"请先执行 rl stop 并等待停机确认后再校准 IMU\r\n">();
      return 1;
    }
    app->imu_recal_req_.store(true, std::memory_order_release);
    xSemaphoreGive(app->ctrl_mutex_);
    STDIO::Printf<"保持底盘静止，正在采样校准 BMI088 陀螺零偏...\r\n">();
    LibXR::Thread::Sleep(300);
    app->PrintStatus();
    return 0;
  }

  STDIO::Printf<"用法: rl <status|ping|diag [s]|dump|trace [index]|bench [n]|model <chassis|full>|mode [rl_headless|lqr_headless|rl_full|lqr_full|direct]|profile [p0..p5]|tune [key val]|zero <preset|nom|raw|floor [check|show]>|scale <0..1>|mit <imp|tau>|wheelmap ...|imumap ...|cal|arm|run [s] [vx] [wz] [dz]|stop>\r\n">();
  return 1;
}

}  // namespace mc02_rl
