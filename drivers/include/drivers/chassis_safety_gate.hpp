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

  using Routes = HipCanScheduler::BusMasks;
  static constexpr std::uint32_t kSpacingUs = 2000U;

  // One bit per (hip, bus) per pass. A repeated stop merges new destinations
  // without restarting the rotation, resending completed routes or buying time.
  template <typename SendHipFn, typename SendWheelFn>
  void BeginStopMasks(const Routes& hips, std::uint8_t wheels, SendHipFn&& hip,
                      SendWheelFn&& wheel, std::uint8_t max_retry_ticks = 16U) {
    Begin(hips, wheels, hip, wheel, max_retry_ticks, false, 0U);
  }

  template <typename SendHipFn, typename SendWheelFn>
  void BeginAt(std::uint32_t now_us, const Routes& hips, std::uint8_t wheels,
               SendHipFn&& hip, SendWheelFn&& wheel) {
    Begin(hips, wheels, hip, wheel, 16U, true, now_us);
  }

  // Host/legacy API: caller provides one opportunity per tick. The stop
  // rotation is independent of the normal command scheduler.
  template <typename SendHipFn, typename SendWheelFn>
  bool StepTick(HipCanScheduler&, SendHipFn&& hip, SendWheelFn&& wheel) {
    if (!Active()) return false;
    Advance(kAllCanBusesMask, hip, wheel, false, 0U);
    return true;
  }

  // Hardware path. Busy buses cannot consume another bus's retry budget.
  // Require the software and hardware queues to drain between submissions.
  template <typename SendHipFn, typename SendWheelFn>
  bool StepAt(std::uint32_t now_us, std::uint8_t idle, SendHipFn&& hip, SendWheelFn&& wheel) {
    if (!Active()) return false;
    if (now_us - started_us_ >= 64000U) stop_incomplete_ = true;
    const auto ready = static_cast<std::uint8_t>(idle & SpacedBuses(now_us));
    draining_ &= static_cast<std::uint8_t>(~ready);
    Advance(ready, hip, wheel, true, now_us);
    return true;
  }

  std::uint8_t SpacedBuses(std::uint32_t now_us) const {
    std::uint8_t ready = kAllCanBusesMask;
    for (unsigned b = 0; b < kHipSchedulerMaxBuses; ++b) {
      if ((clock_mask_ & (1U << b)) && now_us - last_us_[b] < kSpacingUs)
        ready &= static_cast<std::uint8_t>(~(1U << b));
    }
    return ready;
  }

  bool Active() const { return (active_ | draining_) != 0; }
  bool StopIncomplete() const { return stop_incomplete_; }
  std::uint32_t TxFailCount() const { return tx_fail_count_; }
  std::uint8_t PendingHipMask() const {
    std::uint8_t mask = 0;
    for (unsigned i = 0; i < kHipSchedulerMaxHips; ++i)
      if ((first_[i] | second_[i]) & active_) mask |= 1U << i;
    return mask;
  }
  std::uint8_t InitialHipMask() const {
    std::uint8_t mask = 0;
    for (unsigned i = 0; i < kHipSchedulerMaxHips; ++i)
      if (targets_[i]) mask |= 1U << i;
    return mask;
  }
  const Routes& UnresolvedHipBusMasks() const { return unresolved_; }
  std::uint8_t UnresolvedWheelBusMask() const { return wheel_pending_; }
  bool HasUnresolved() const {
    if (wheel_pending_) return true;
    for (auto mask : unresolved_) if (mask) return true;
    return false;
  }

 private:
  template <typename H, typename W>
  void Begin(const Routes& hips, std::uint8_t wheels, H& hip, W& wheel,
             std::uint8_t budget, bool timed, std::uint32_t now) {
    const bool merging = Active();
    if (!merging) {
      targets_.fill(0);
      first_.fill(0);
      second_.fill(0);
      wheel_mask_ = 0;
      wheel_repeat_ = 0;
      cursor_.fill(0);
      remaining_.fill(static_cast<unsigned>(budget) + 1U);
      started_us_ = now;
    }
    const auto new_wheels = static_cast<std::uint8_t>(
        (wheels | wheel_pending_) & kAllCanBusesMask & ~wheel_mask_);
    wheel_mask_ |= new_wheels;
    wheel_repeat_ |= new_wheels;
    wheel_pending_ |= new_wheels;
    active_ |= new_wheels;
    for (unsigned i = 0; i < kHipSchedulerMaxHips; ++i) {
      const auto added = static_cast<std::uint8_t>(
          (hips[i] | unresolved_[i]) & kAllCanBusesMask & ~targets_[i]);
      targets_[i] |= added;
      first_[i] |= added;
      second_[i] |= added;
      active_ |= added;
    }
    if (merging) return;
    // Always attempt wheel zero immediately. A new stop cannot bypass the
    // previous batch's minimum spacing, even if a timeout just expired.
    Advance(timed ? SpacedBuses(now) : kAllCanBusesMask, hip, wheel, timed, now, true);
  }

  template <typename H, typename W>
  void Advance(std::uint8_t ready, H& hip, W& wheel, bool timed, std::uint32_t now,
               bool initial = false) {
    for (unsigned b = 0; b < kHipSchedulerMaxBuses; ++b) {
      const auto bit = static_cast<std::uint8_t>(1U << b);
      if (!(active_ & bit)) continue;
      if (!(ready & bit) && !initial) continue;
      if (wheel_mask_ & bit) {
        if (wheel(b)) {
          if (wheel_repeat_ & bit) wheel_repeat_ &= ~bit;
          else wheel_pending_ &= ~bit;
          if (timed) draining_ |= bit;
        } else {
          wheel_pending_ |= bit;
          ++tx_fail_count_;
        }
      }
      if (!(ready & bit)) continue;
      // Rotate on failure too: a non-responsive destination must not starve peers.
      for (unsigned n = 0; n < kHipSchedulerMaxHips; ++n) {
        const unsigned i = (cursor_[b] + n) % kHipSchedulerMaxHips;
        if (!(second_[i] & bit)) continue;
        cursor_[b] = (i + 1U) % kHipSchedulerMaxHips;
        if (hip(i, b)) {
          auto& pass = (first_[i] & bit) ? first_ : second_;
          pass[i] &= ~bit;
          unresolved_[i] &= ~bit;
          if (timed) draining_ |= bit;
        } else {
          unresolved_[i] |= bit;
          ++tx_fail_count_;
        }
        break;
      }
      if (timed) {
        clock_mask_ |= bit;
        last_us_[b] = now;
      }
      std::uint8_t owed = wheel_pending_;
      for (auto m : second_) owed |= m;
      if (!(owed & bit)) {
        active_ &= ~bit;
      } else if (!remaining_[b] || --remaining_[b] == 0U) {
        // Include routes not yet tried, and those still owed a redundant pass.
        for (unsigned i = 0; i < kHipSchedulerMaxHips; ++i) unresolved_[i] |= second_[i] & bit;
        active_ &= ~bit;
        stop_incomplete_ = true;
      }
    }
    // Pending redundancy is normal while Active. Only a timeout/exhaustion
    // latches incomplete. Transient enqueue failures remain in TxFailCount().
    if (!Active()) stop_incomplete_ = HasUnresolved();
  }

  Routes targets_{}, first_{}, second_{}, unresolved_{};
  std::array<std::uint8_t, kHipSchedulerMaxBuses> cursor_{};
  std::array<std::uint16_t, kHipSchedulerMaxBuses> remaining_{};
  std::array<std::uint32_t, kHipSchedulerMaxBuses> last_us_{};
  std::uint32_t started_us_ = 0, tx_fail_count_ = 0;
  std::uint8_t active_ = 0, draining_ = 0, clock_mask_ = 0;
  std::uint8_t wheel_mask_ = 0, wheel_pending_ = 0, wheel_repeat_ = 0;
  bool stop_incomplete_ = false;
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
