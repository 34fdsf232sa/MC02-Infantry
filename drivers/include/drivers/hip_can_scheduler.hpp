#pragma once

#include <algorithm>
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
    const std::array<bool, kHipSchedulerMaxBuses>& bus_rx_seen, bool broadcast_unknown_buses) {
  if (hip_idx >= kHipSchedulerMaxHips) {
    return 0U;
  }
  if (hip_bus_known[hip_idx] && hip_known_bus[hip_idx] < kHipSchedulerMaxBuses) {
    return static_cast<std::uint8_t>(1U << hip_known_bus[hip_idx]);
  }

  bool any_hip_known = false;
  std::uint8_t first_hip_bus = 0U;
  for (std::size_t k = 0; k < kHipSchedulerMaxHips; ++k) {
    if (hip_bus_known[k] && hip_known_bus[k] < kHipSchedulerMaxBuses) {
      any_hip_known = true;
      first_hip_bus = hip_known_bus[k];
      break;
    }
  }

  if (!broadcast_unknown_buses) {
    return static_cast<std::uint8_t>(1U << first_hip_bus);
  }
  if (!any_hip_known) {
    return kAllCanBusesMask;
  }

  std::uint8_t live_rx_mask = 0U;
  for (std::size_t b = 0; b < kHipSchedulerMaxBuses; ++b) {
    if (bus_rx_seen[b]) {
      live_rx_mask = static_cast<std::uint8_t>(live_rx_mask | static_cast<std::uint8_t>(1U << b));
    }
  }
  return static_cast<std::uint8_t>((1U << first_hip_bus) | live_rx_mask);
}

// 小米铁蛋关节电机 CAN 节拍调度器（按物理总线互斥，LRU 公平轮转）：
//   所有小米关节共用标准反馈帧 ID 0x006（仅靠 data[0]&0x0F 区分电机 ID），而 MC02 控制帧
//   ID (0x002..0x005) 仲裁优先级严格高于 0x006。若同一周期内对同一总线上多台小米电机连发，
//   主机占线结束瞬间多台电机会同时在 0x006 上发送并直接在数据域 data[0] 碰撞报 Bit1 Error。
//   本调度器保证同一物理总线上每个控制周期最多只发出 1 帧小米控制/查询帧。
class HipCanScheduler {
 public:
  void Reset() {
    last_tx_seq_.fill(0U);
    tx_epoch_ = 0U;
  }

  // 根据各电机本拍计划占用的总线 bitmask，按最久未发 (LRU) 顺序选出互不冲突的子集，
  // 返回待发送的 hip 掩码 (bit0..3)。
  std::uint8_t PickForTick(const std::array<std::uint8_t, kHipSchedulerMaxHips>& bus_masks) {
    std::array<std::size_t, kHipSchedulerMaxHips> order{0U, 1U, 2U, 3U};
    std::sort(order.begin(), order.end(), [this](std::size_t a, std::size_t b) {
      const std::int32_t diff =
          static_cast<std::int32_t>(last_tx_seq_[a] - last_tx_seq_[b]);
      if (diff != 0) {
        return diff < 0;
      }
      return a < b;
    });

    ++tx_epoch_;
    std::uint8_t used_buses = 0U;
    std::uint8_t picked_mask = 0U;
    for (std::size_t idx : order) {
      const std::uint8_t bm = static_cast<std::uint8_t>(bus_masks[idx] & kAllCanBusesMask);
      if (bm == 0U || (used_buses & bm) != 0U) {
        continue;
      }
      picked_mask = static_cast<std::uint8_t>(picked_mask | static_cast<std::uint8_t>(1U << idx));
      used_buses = static_cast<std::uint8_t>(used_buses | bm);
      last_tx_seq_[idx] = tx_epoch_;
    }
    return picked_mask;
  }

 private:
  std::array<std::uint32_t, kHipSchedulerMaxHips> last_tx_seq_{0U, 0U, 0U, 0U};
  std::uint32_t tx_epoch_{0U};
};

}  // namespace drivers
