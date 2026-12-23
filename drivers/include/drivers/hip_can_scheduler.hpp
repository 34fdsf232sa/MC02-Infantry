#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace drivers {

inline constexpr std::size_t kHipSchedulerMaxHips = 4;
inline constexpr std::size_t kHipSchedulerMaxBuses = 3;
inline constexpr std::uint8_t kAllCanBusesMask = 0x07U;

// 解析单个小米铁蛋关节电机在某次 ping 周期应当探测的 CAN 总线掩码 (bit0..2 -> CAN1..3)：
//   1. 已知总线：只发往其已确认的总线，绝不向其它总线泛洪；
//   2. 未知总线且未允许广播：发往已知髋电机所在总线（若全部未知则默认 CAN1）；
//   3. 未知总线且允许广播：
//      - 若 4 个髋电机全未上线：广播全部 3 条总线 (0x07)，不被大疆轮电机所在总线遮蔽；
//      - 若已有至少 1 个髋电机上线：只探测已知髋总线及曾经观测到任意 RX 帧的活跃总线，
//        避免向悬空未接端接电阻的空总线连发触发 AutoRetransmission ACK 错误风暴。
inline std::uint8_t ResolveHipPingBusMask(
    std::size_t hip_idx, const std::array<bool, kHipSchedulerMaxHips>& hip_bus_known,
    const std::array<std::uint8_t, kHipSchedulerMaxHips>& hip_known_bus,
    const std::array<bool, kHipSchedulerMaxBuses>& bus_rx_seen, bool broadcast_unknown_buses,
    std::uint8_t allowed_bus_mask = kAllCanBusesMask) {
  allowed_bus_mask = static_cast<std::uint8_t>(allowed_bus_mask & kAllCanBusesMask);
  if (allowed_bus_mask == 0U) {
    return 0U;
  }
  if (hip_idx >= kHipSchedulerMaxHips) {
    return 0U;
  }
  if (hip_bus_known[hip_idx] && hip_known_bus[hip_idx] < kHipSchedulerMaxBuses &&
      (allowed_bus_mask & static_cast<std::uint8_t>(1U << hip_known_bus[hip_idx])) != 0U) {
    return static_cast<std::uint8_t>(1U << hip_known_bus[hip_idx]);
  }

  std::uint8_t known_hip_bus_mask = 0U;
  for (std::size_t k = 0; k < kHipSchedulerMaxHips; ++k) {
    if (hip_bus_known[k] && hip_known_bus[k] < kHipSchedulerMaxBuses &&
        (allowed_bus_mask & static_cast<std::uint8_t>(1U << hip_known_bus[k])) != 0U) {
      known_hip_bus_mask = static_cast<std::uint8_t>(
          known_hip_bus_mask | static_cast<std::uint8_t>(1U << hip_known_bus[k]));
    }
  }

  if (!broadcast_unknown_buses) {
    if (known_hip_bus_mask != 0U) return known_hip_bus_mask;
    return static_cast<std::uint8_t>(allowed_bus_mask & static_cast<std::uint8_t>(-allowed_bus_mask));
  }
  if (known_hip_bus_mask == 0U) {
    return allowed_bus_mask;
  }

  std::uint8_t live_rx_mask = 0U;
  for (std::size_t b = 0; b < kHipSchedulerMaxBuses; ++b) {
    if (bus_rx_seen[b] && (allowed_bus_mask & static_cast<std::uint8_t>(1U << b)) != 0U) {
      live_rx_mask = static_cast<std::uint8_t>(live_rx_mask | static_cast<std::uint8_t>(1U << b));
    }
  }
  return static_cast<std::uint8_t>((known_hip_bus_mask | live_rx_mask) & allowed_bus_mask);
}

// 小米铁蛋关节电机 CAN 节拍调度器（按物理总线互斥，有界重试轮转）：
//   所有小米关节共用标准反馈帧 ID 0x006（仅靠 data[0]&0x0F 区分电机 ID），而 MC02 控制帧
//   ID (0x002..0x005) 仲裁优先级严格高于 0x006。对同一总线上多台电机连发可能使反馈等待仲裁，
//   多台电机若同时发送 0x006 且数据不同，会在数据域发生位错误。
//   空闲查询用 SelectForTick + CommitAccepted，按实际入队结果轮转。
//   间隔以入队时间为准，底层队列积压时仍可能在恢复后连续发送。
class HipCanScheduler {
 public:
  using BusMasks = std::array<std::uint8_t, kHipSchedulerMaxHips>;

  void Reset() { *this = HipCanScheduler{}; }

  // Selection alone never advances the rotation. Zero masks are ineligible.
  std::uint8_t SelectForTick(const BusMasks& bus_masks) const {
    std::uint8_t used_buses = 0U;
    std::uint8_t picked_mask = 0U;
    for (std::size_t idx : order_) {
      const std::uint8_t bm = static_cast<std::uint8_t>(bus_masks[idx] & kAllCanBusesMask);
      if (bm == 0U || (used_buses & bm) != 0U) {
        continue;
      }
      picked_mask = static_cast<std::uint8_t>(picked_mask | static_cast<std::uint8_t>(1U << idx));
      used_buses = static_cast<std::uint8_t>(used_buses | bm);
    }
    return picked_mask;
  }

  // Call once per batch, including total failure. Both arguments are hip masks.
  // First failure keeps priority. A second failure yields to the rest of the
  // rotation, bounding the wait to two attempts per continuously eligible peer.
  void CommitAccepted(std::uint8_t attempted, std::uint8_t accepted) {
    accepted &= attempted;
    const auto failed = static_cast<std::uint8_t>(attempted & ~accepted);
    const auto deferred = static_cast<std::uint8_t>(failed & retry_mask_);
    const auto rotate = static_cast<std::uint8_t>(accepted | deferred);
    retry_mask_ = static_cast<std::uint8_t>((retry_mask_ & ~attempted) | (failed & ~deferred));

    const auto previous = order_;
    std::size_t next = 0;
    for (std::size_t idx : previous) {
      if ((rotate & (1U << idx)) == 0U) {
        order_[next++] = idx;
      }
    }
    // Simultaneous sends retain the original hip-index tie break.
    for (std::size_t idx = 0; idx < kHipSchedulerMaxHips; ++idx) {
      if ((rotate & (1U << idx)) != 0U) {
        order_[next++] = idx;
      }
    }
  }

  // Compatibility for callers that rotate on every pick (including stop retries).
  std::uint8_t PickForTick(const BusMasks& bus_masks) {
    const auto picked = SelectForTick(bus_masks);
    CommitAccepted(picked, picked);
    return picked;
  }

  // Use the same monotonic uint32 millisecond clock for both calls. Mask each
  // idle candidate before selection. Missed intervals never accumulate credit.
  std::uint8_t ReadyIdleBuses(std::uint32_t now_ms, std::uint32_t spacing_ms) const {
    std::uint8_t ready = kAllCanBusesMask;
    for (std::size_t bus = 0; bus < kHipSchedulerMaxBuses; ++bus) {
      const auto bit = static_cast<std::uint8_t>(1U << bus);
      if ((idle_seen_ & bit) != 0U && now_ms - last_idle_ms_[bus] < spacing_ms) {
        ready &= static_cast<std::uint8_t>(~bit);
      }
    }
    return ready;
  }

  // Record each successful bus separately, including partial broadcasts.
  void RecordIdleEnqueue(std::size_t bus, std::uint32_t now_ms) {
    if (bus >= kHipSchedulerMaxBuses) return;
    last_idle_ms_[bus] = now_ms;
    idle_seen_ = static_cast<std::uint8_t>(idle_seen_ | (1U << bus));
  }

 private:
  std::array<std::size_t, kHipSchedulerMaxHips> order_{0U, 1U, 2U, 3U};
  std::uint8_t retry_mask_ = 0U;
  std::array<std::uint32_t, kHipSchedulerMaxBuses> last_idle_ms_{};
  std::uint8_t idle_seen_ = 0U;
};

}  // namespace drivers
