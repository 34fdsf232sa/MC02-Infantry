#pragma once

// 无 HAL / RTOS 依赖的底盘安全状态门控原语（主机单测与 STM32H7 固件共用）：
//   1. SafeElapsedMs: 带 5 ms ISR 抖动容限且拒绝 >= 2^31 ms 伪新鲜的时间差；
//   2. DeadmanGate:   严格区分蓝牙掉线与真实松键的死区释放锁存器（解决 Blocker A）；
//   3. StopGenerationGate: 原子停机代次计数，防止挂起启动/校准/调参竞态覆写 rl stop（解决 Blocker B）；
//   4. DisableRetryTracker: 精确按已知/已使能 ID->总线映射重发 0xFD 停机帧、统计入队失败并锁存未确认停机（解决 Blocker D）。

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "drivers/hip_can_scheduler.hpp"

namespace drivers {

inline constexpr std::uint32_t kMaxFutureSkewMs = 5U;
inline constexpr std::uint32_t kStaleElapsedMs = 0xFFFFFFFFU;

inline std::uint32_t SafeElapsedMs(std::uint32_t now_ms, std::uint32_t past_ms) {
  const auto diff = static_cast<std::int32_t>(now_ms - past_ms);
  if (diff >= 0) {
    return static_cast<std::uint32_t>(diff);
  }
  if (diff >= -static_cast<std::int32_t>(kMaxFutureSkewMs)) {
    return 0U;
  }
  return kStaleElapsedMs;
}

class DeadmanGate {
 public:
  void Latch(std::uint32_t current_cmd_seq, bool has_seq = true) {
    release_required_ = true;
    has_latch_seq_ = has_seq;
    latch_cmd_seq_ = current_cmd_seq;
  }

  bool Evaluate(bool uart_online, bool bt_connected, bool l1_pressed,
                std::uint32_t cmd_frame_count) {
    // 串口超时或仅蓝牙掉线（即使 Pico UART 仍在线）均必须保持/重锁释放要求，绝不可当作松键
    if (!uart_online || !bt_connected) {
      Latch(cmd_frame_count, true);
      return false;
    }
    if (!l1_pressed) {
      if (!has_latch_seq_ || cmd_frame_count != latch_cmd_seq_) {
        release_required_ = false;
        has_latch_seq_ = false;
      }
      return false;
    }
    return !release_required_;
  }

  bool ReleaseRequired() const { return release_required_; }

 private:
  bool release_required_ = true;
  bool has_latch_seq_ = false;
  std::uint32_t latch_cmd_seq_ = 0U;
};

class StopGenerationGate {
 public:
  std::uint32_t Capture() const { return gen_.load(std::memory_order_seq_cst); }
  std::uint32_t Invalidate() { return gen_.fetch_add(1U, std::memory_order_seq_cst) + 1U; }
  bool Matches(std::uint32_t captured) const {
    return gen_.load(std::memory_order_seq_cst) == captured;
  }

 private:
  std::atomic<std::uint32_t> gen_{0U};
};

class DisableRetryTracker {
 public:
  static constexpr std::uint8_t kUnknownBus = 0xFFU;

  template <typename SendHipFn, typename SendWheelFn>
  void BeginStop(const std::array<std::uint8_t, kHipSchedulerMaxHips>& known_or_enabled_buses,
                 std::uint8_t wheel_bus_mask, SendHipFn&& send_hip_fn,
                 SendWheelFn&& send_wheel_fn, std::uint8_t max_retry_ticks = 16U) {
    std::array<std::uint8_t, kHipSchedulerMaxHips> hip_bus_masks{};
    for (std::size_t k = 0; k < kHipSchedulerMaxHips; ++k) {
      if (known_or_enabled_buses[k] < kHipSchedulerMaxBuses) {
        hip_bus_masks[k] = static_cast<std::uint8_t>(1U << known_or_enabled_buses[k]);
      }
    }
    BeginStopMasks(hip_bus_masks, wheel_bus_mask, static_cast<SendHipFn&&>(send_hip_fn),
                   static_cast<SendWheelFn&&>(send_wheel_fn), max_retry_ticks);
  }

  template <typename SendHipFn, typename SendWheelFn>
  void BeginStopMasks(const std::array<std::uint8_t, kHipSchedulerMaxHips>& hip_bus_masks,
                      std::uint8_t wheel_bus_mask, SendHipFn&& send_hip_fn,
                      SendWheelFn&& send_wheel_fn, std::uint8_t max_retry_ticks = 16U) {
    for (std::size_t k = 0; k < kHipSchedulerMaxHips; ++k) {
      unresolved_hip_bus_masks_[k] = static_cast<std::uint8_t>(
          (unresolved_hip_bus_masks_[k] | pending_hip_bus_masks_[k]) & kAllCanBusesMask);
    }
    unresolved_wheel_bus_mask_ = static_cast<std::uint8_t>(
        (unresolved_wheel_bus_mask_ | wheel_retry_mask_) & kAllCanBusesMask);

    const std::uint8_t target_wheel_mask = static_cast<std::uint8_t>(
        (wheel_bus_mask & kAllCanBusesMask) | unresolved_wheel_bus_mask_);
    std::array<std::uint8_t, kHipSchedulerMaxHips> target_hip_masks{};
    for (std::size_t k = 0; k < kHipSchedulerMaxHips; ++k) {
      target_hip_masks[k] = static_cast<std::uint8_t>(
          (hip_bus_masks[k] & kAllCanBusesMask) | unresolved_hip_bus_masks_[k]);
    }

    const bool prev_incomplete = stop_incomplete_;
    wheel_bus_mask_ = target_wheel_mask;
    wheel_retry_mask_ = 0U;
    initial_hip_bus_masks_ = target_hip_masks;
    initial_hip_mask_ = 0U;
    pending_hip_bus_masks_.fill(0U);

    for (std::size_t b = 0; b < kHipSchedulerMaxBuses; ++b) {
      const auto bit = static_cast<std::uint8_t>(1U << b);
      if ((target_wheel_mask & bit) == 0U) {
        continue;
      }
      if (send_wheel_fn(b)) {
        unresolved_wheel_bus_mask_ = static_cast<std::uint8_t>(
            unresolved_wheel_bus_mask_ & static_cast<std::uint8_t>(~bit));
      } else {
        wheel_retry_mask_ = static_cast<std::uint8_t>(wheel_retry_mask_ | bit);
        unresolved_wheel_bus_mask_ = static_cast<std::uint8_t>(unresolved_wheel_bus_mask_ | bit);
        ++tx_fail_count_;
      }
    }

    bool any_hip_failed = false;
    for (std::size_t k = 0; k < kHipSchedulerMaxHips; ++k) {
      const std::uint8_t mask = target_hip_masks[k];
      if (mask == 0U) {
        continue;
      }
      initial_hip_mask_ =
          static_cast<std::uint8_t>(initial_hip_mask_ | static_cast<std::uint8_t>(1U << k));
      for (std::size_t b = 0; b < kHipSchedulerMaxBuses; ++b) {
        const auto bit = static_cast<std::uint8_t>(1U << b);
        if ((mask & bit) == 0U) {
          continue;
        }
        if (send_hip_fn(k, static_cast<std::uint8_t>(b))) {
          unresolved_hip_bus_masks_[k] = static_cast<std::uint8_t>(
              unresolved_hip_bus_masks_[k] & static_cast<std::uint8_t>(~bit));
        } else {
          unresolved_hip_bus_masks_[k] =
              static_cast<std::uint8_t>(unresolved_hip_bus_masks_[k] | bit);
          any_hip_failed = true;
          ++tx_fail_count_;
        }
      }
    }

    passes_left_ = any_hip_failed ? 2U : (initial_hip_mask_ != 0U ? 1U : 0U);
    pending_hip_bus_masks_ = initial_hip_bus_masks_;
    retry_ticks_left_ =
        (passes_left_ > 0U || wheel_retry_mask_ != 0U) ? max_retry_ticks : 0U;
    stop_incomplete_ = HasUnresolved() || (prev_incomplete && Active());
  }

  template <typename SendHipFn, typename SendWheelFn>
  bool StepTick(HipCanScheduler& sched, SendHipFn&& send_hip_fn, SendWheelFn&& send_wheel_fn) {
    if (!Active()) {
      return false;
    }

    const auto check_wheel_mask = static_cast<std::uint8_t>(wheel_bus_mask_ | wheel_retry_mask_);
    for (std::size_t b = 0; b < kHipSchedulerMaxBuses; ++b) {
      const auto bit = static_cast<std::uint8_t>(1U << b);
      if ((check_wheel_mask & bit) == 0U) {
        continue;
      }
      if (send_wheel_fn(b)) {
        wheel_retry_mask_ =
            static_cast<std::uint8_t>(wheel_retry_mask_ & static_cast<std::uint8_t>(~bit));
        unresolved_wheel_bus_mask_ = static_cast<std::uint8_t>(
            unresolved_wheel_bus_mask_ & static_cast<std::uint8_t>(~bit));
      } else {
        wheel_retry_mask_ = static_cast<std::uint8_t>(wheel_retry_mask_ | bit);
        unresolved_wheel_bus_mask_ = static_cast<std::uint8_t>(unresolved_wheel_bus_mask_ | bit);
        ++tx_fail_count_;
      }
    }

    if (PendingHipMask() != 0U) {
      std::array<std::uint8_t, kHipSchedulerMaxHips> bus_masks{};
      std::array<std::uint8_t, kHipSchedulerMaxHips> target_bus{};
      for (std::size_t k = 0; k < kHipSchedulerMaxHips; ++k) {
        const std::uint8_t pending_mask =
            static_cast<std::uint8_t>(pending_hip_bus_masks_[k] & kAllCanBusesMask);
        if (pending_mask == 0U) {
          continue;
        }
        const std::uint8_t urgent_mask =
            static_cast<std::uint8_t>(pending_mask & unresolved_hip_bus_masks_[k]);
        const std::uint8_t select_mask = (urgent_mask != 0U) ? urgent_mask : pending_mask;
        for (std::size_t b = 0; b < kHipSchedulerMaxBuses; ++b) {
          const auto bbit = static_cast<std::uint8_t>(1U << b);
          if ((select_mask & bbit) != 0U) {
            bus_masks[k] = bbit;
            target_bus[k] = static_cast<std::uint8_t>(b);
            break;
          }
        }
      }
      const std::uint8_t picked = sched.PickForTick(bus_masks);
      if (picked == 0U) {
        for (std::size_t k = 0; k < kHipSchedulerMaxHips; ++k) {
          unresolved_hip_bus_masks_[k] = static_cast<std::uint8_t>(
              (unresolved_hip_bus_masks_[k] | pending_hip_bus_masks_[k]) & kAllCanBusesMask);
        }
        pending_hip_bus_masks_.fill(0U);
        passes_left_ = 0U;
        stop_incomplete_ = true;
      } else {
        for (std::size_t k = 0; k < kHipSchedulerMaxHips; ++k) {
          const auto kbit = static_cast<std::uint8_t>(1U << k);
          if ((picked & kbit) == 0U) {
            continue;
          }
          const std::uint8_t bus = target_bus[k];
          const auto bbit = static_cast<std::uint8_t>(1U << bus);
          if (send_hip_fn(k, bus)) {
            pending_hip_bus_masks_[k] = static_cast<std::uint8_t>(
                pending_hip_bus_masks_[k] & static_cast<std::uint8_t>(~bbit));
            unresolved_hip_bus_masks_[k] = static_cast<std::uint8_t>(
                unresolved_hip_bus_masks_[k] & static_cast<std::uint8_t>(~bbit));
          } else {
            unresolved_hip_bus_masks_[k] =
                static_cast<std::uint8_t>(unresolved_hip_bus_masks_[k] | bbit);
            ++tx_fail_count_;
          }
        }
      }
    }

    if (PendingHipMask() == 0U && passes_left_ > 0U) {
      --passes_left_;
      if (passes_left_ > 0U) {
        pending_hip_bus_masks_ = initial_hip_bus_masks_;
      }
    }

    if (passes_left_ == 0U && wheel_retry_mask_ == 0U) {
      retry_ticks_left_ = 0U;
      stop_incomplete_ = HasUnresolved();
      return true;
    }

    if (retry_ticks_left_ > 0U) {
      --retry_ticks_left_;
    }
    if (retry_ticks_left_ == 0U) {
      stop_incomplete_ = true;
      passes_left_ = 0U;
      pending_hip_bus_masks_.fill(0U);
      wheel_retry_mask_ = 0U;
    }
    return true;
  }

  bool Active() const { return passes_left_ > 0U || wheel_retry_mask_ != 0U; }
  bool StopIncomplete() const { return stop_incomplete_; }
  std::uint32_t TxFailCount() const { return tx_fail_count_; }
  std::uint8_t PendingHipMask() const {
    std::uint8_t mask = 0U;
    for (std::size_t k = 0; k < kHipSchedulerMaxHips; ++k) {
      if ((pending_hip_bus_masks_[k] & kAllCanBusesMask) != 0U) {
        mask = static_cast<std::uint8_t>(mask | static_cast<std::uint8_t>(1U << k));
      }
    }
    return mask;
  }
  std::uint8_t InitialHipMask() const { return initial_hip_mask_; }
  const std::array<std::uint8_t, kHipSchedulerMaxHips>& UnresolvedHipBusMasks() const {
    return unresolved_hip_bus_masks_;
  }
  std::uint8_t UnresolvedWheelBusMask() const { return unresolved_wheel_bus_mask_; }
  bool HasUnresolved() const {
    if ((unresolved_wheel_bus_mask_ & kAllCanBusesMask) != 0U) {
      return true;
    }
    for (std::uint8_t m : unresolved_hip_bus_masks_) {
      if ((m & kAllCanBusesMask) != 0U) {
        return true;
      }
    }
    return false;
  }

 private:
  std::array<std::uint8_t, kHipSchedulerMaxHips> initial_hip_bus_masks_{0U, 0U, 0U, 0U};
  std::array<std::uint8_t, kHipSchedulerMaxHips> pending_hip_bus_masks_{0U, 0U, 0U, 0U};
  std::array<std::uint8_t, kHipSchedulerMaxHips> unresolved_hip_bus_masks_{0U, 0U, 0U, 0U};
  std::uint8_t initial_hip_mask_ = 0U;
  std::uint8_t passes_left_ = 0U;
  std::uint8_t wheel_bus_mask_ = 0U;
  std::uint8_t wheel_retry_mask_ = 0U;
  std::uint8_t unresolved_wheel_bus_mask_ = 0U;
  std::uint8_t retry_ticks_left_ = 0U;
  bool stop_incomplete_ = false;
  std::uint32_t tx_fail_count_ = 0U;
};

class WarmupFeedbackGate {
 public:
  void Reset() {
    enabled_mask_ = 0U;
    baseline_valid_mask_ = 0U;
    fresh_mask_ = 0U;
    expected_buses_.fill(0xFFU);
    enable_rx_counts_.fill(0U);
  }

  void OnHipEnabled(std::size_t idx, std::uint8_t expected_bus, bool baseline_valid,
                    std::uint32_t post_enqueue_rx_count) {
    if (idx >= kHipSchedulerMaxHips) {
      return;
    }
    const auto bit = static_cast<std::uint8_t>(1U << idx);
    enabled_mask_ = static_cast<std::uint8_t>(enabled_mask_ | bit);
    fresh_mask_ = static_cast<std::uint8_t>(fresh_mask_ & static_cast<std::uint8_t>(~bit));
    if (baseline_valid && expected_bus < kHipSchedulerMaxBuses) {
      baseline_valid_mask_ = static_cast<std::uint8_t>(baseline_valid_mask_ | bit);
      expected_buses_[idx] = expected_bus;
      enable_rx_counts_[idx] = post_enqueue_rx_count;
    } else {
      baseline_valid_mask_ =
          static_cast<std::uint8_t>(baseline_valid_mask_ & static_cast<std::uint8_t>(~bit));
      expected_buses_[idx] = 0xFFU;
      enable_rx_counts_[idx] = 0U;
    }
  }

  void ObserveHipFeedback(std::size_t idx, bool fresh_and_valid, std::uint8_t bus,
                          std::uint32_t rx_count) {
    if (idx >= kHipSchedulerMaxHips) {
      return;
    }
    const auto bit = static_cast<std::uint8_t>(1U << idx);
    if ((enabled_mask_ & bit) == 0U || (baseline_valid_mask_ & bit) == 0U) {
      return;
    }
    if (!fresh_and_valid || bus >= kHipSchedulerMaxBuses || bus != expected_buses_[idx]) {
      fresh_mask_ = static_cast<std::uint8_t>(fresh_mask_ & static_cast<std::uint8_t>(~bit));
      return;
    }
    if (rx_count != enable_rx_counts_[idx]) {
      fresh_mask_ = static_cast<std::uint8_t>(fresh_mask_ | bit);
    }
  }

  bool AllHipsConfirmed() const {
    return (enabled_mask_ & 0x0FU) == 0x0FU && (baseline_valid_mask_ & 0x0FU) == 0x0FU &&
           (fresh_mask_ & 0x0FU) == 0x0FU;
  }
  std::uint8_t ConfirmedMask() const { return static_cast<std::uint8_t>(fresh_mask_ & 0x0FU); }
  std::uint8_t EnabledMask() const { return static_cast<std::uint8_t>(enabled_mask_ & 0x0FU); }
  std::uint8_t BaselineValidMask() const {
    return static_cast<std::uint8_t>(baseline_valid_mask_ & 0x0FU);
  }

 private:
  std::uint8_t enabled_mask_ = 0U;
  std::uint8_t baseline_valid_mask_ = 0U;
  std::uint8_t fresh_mask_ = 0U;
  std::array<std::uint8_t, kHipSchedulerMaxHips> expected_buses_{0xFFU, 0xFFU, 0xFFU, 0xFFU};
  std::array<std::uint32_t, kHipSchedulerMaxHips> enable_rx_counts_{0U, 0U, 0U, 0U};
};

}  // namespace drivers
