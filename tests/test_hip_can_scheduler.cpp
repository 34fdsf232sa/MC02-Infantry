#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

#include "drivers/hip_can_scheduler.hpp"

using drivers::HipCanScheduler;
using drivers::ResolveHipPingBusMask;

namespace {

int PopCount(std::uint8_t mask) {
  int c = 0;
  for (int i = 0; i < 8; ++i) {
    if ((mask & (1U << i)) != 0U) {
      ++c;
    }
  }
  return c;
}

void AssertNoBusConflict(std::uint8_t picked, const std::array<std::uint8_t, 4>& bus_masks) {
  std::uint8_t used = 0U;
  for (std::size_t k = 0; k < 4; ++k) {
    if ((picked & (1U << k)) == 0U) {
      continue;
    }
    EXPECT_NE(bus_masks[k], 0U);
    EXPECT_EQ(used & bus_masks[k], 0U) << "hip " << k << " collided on bus mask";
    used = static_cast<std::uint8_t>(used | bus_masks[k]);
  }
}

}  // namespace

TEST(HipCanScheduler, SingleBusStrictRoundRobin) {
  HipCanScheduler sched;
  const std::array<std::uint8_t, 4> masks{0x01U, 0x01U, 0x01U, 0x01U};
  const std::array<std::uint8_t, 8> expected{0x01U, 0x02U, 0x04U, 0x08U,
                                             0x01U, 0x02U, 0x04U, 0x08U};
  for (std::size_t t = 0; t < expected.size(); ++t) {
    const std::uint8_t picked = sched.PickForTick(masks);
    EXPECT_EQ(PopCount(picked), 1);
    EXPECT_EQ(picked, expected[t]) << "tick=" << t;
    AssertNoBusConflict(picked, masks);
  }
}

TEST(HipCanScheduler, SplitTwoPlusTwoAlternatesWithoutStarvation) {
  HipCanScheduler sched;
  const std::array<std::uint8_t, 4> masks{0x01U, 0x01U, 0x02U, 0x02U};
  std::array<int, 4> counts{0, 0, 0, 0};

  for (int t = 0; t < 8; ++t) {
    const std::uint8_t picked = sched.PickForTick(masks);
    AssertNoBusConflict(picked, masks);
    EXPECT_EQ(PopCount(picked), 2);
    const std::uint8_t expected = ((t % 2) == 0) ? 0x05U : 0x0AU;
    EXPECT_EQ(picked, expected) << "tick=" << t;
    for (std::size_t k = 0; k < 4; ++k) {
      if ((picked & (1U << k)) != 0U) {
        ++counts[k];
      }
    }
  }
  for (int c : counts) {
    EXPECT_EQ(c, 4);
  }
}

TEST(HipCanScheduler, AsymmetricThreePlusOneFairness) {
  HipCanScheduler sched;
  const std::array<std::uint8_t, 4> masks{0x01U, 0x01U, 0x01U, 0x02U};
  std::array<int, 4> counts{0, 0, 0, 0};

  for (int t = 0; t < 12; ++t) {
    const std::uint8_t picked = sched.PickForTick(masks);
    AssertNoBusConflict(picked, masks);
    EXPECT_EQ(PopCount(picked), 2);
    EXPECT_NE(picked & 0x08U, 0U) << "dedicated bus hip 3 must run every tick";
    for (std::size_t k = 0; k < 4; ++k) {
      if ((picked & (1U << k)) != 0U) {
        ++counts[k];
      }
    }
  }
  EXPECT_EQ(counts[0], 4);
  EXPECT_EQ(counts[1], 4);
  EXPECT_EQ(counts[2], 4);
  EXPECT_EQ(counts[3], 12);
}

TEST(HipCanScheduler, ColdStartBroadcastPicksOnePerTick) {
  HipCanScheduler sched;
  const std::array<std::uint8_t, 4> masks{0x07U, 0x07U, 0x07U, 0x07U};
  std::uint8_t covered = 0U;

  for (int t = 0; t < 4; ++t) {
    const std::uint8_t picked = sched.PickForTick(masks);
    AssertNoBusConflict(picked, masks);
    EXPECT_EQ(PopCount(picked), 1);
    covered = static_cast<std::uint8_t>(covered | picked);
  }
  EXPECT_EQ(covered, 0x0FU);
}

TEST(HipCanScheduler, SubsetMaskSkipsZerosAndResetRestoresOrder) {
  HipCanScheduler sched;
  const std::array<std::uint8_t, 4> subset{0x00U, 0x01U, 0x00U, 0x01U};
  EXPECT_EQ(sched.PickForTick(subset), 0x02U);
  EXPECT_EQ(sched.PickForTick(subset), 0x08U);
  EXPECT_EQ(sched.PickForTick(subset), 0x02U);

  sched.Reset();
  const std::array<std::uint8_t, 4> all_bus0{0x01U, 0x01U, 0x01U, 0x01U};
  EXPECT_EQ(sched.PickForTick(all_bus0), 0x01U);
}

TEST(HipCanScheduler, ResolvePingBusMaskHandlesColdStartAndPartialDiscovery) {
  // 1) 已知总线始终只返回自身总线，哪怕允许广播
  {
    const std::array<bool, 4> known{true, false, false, false};
    const std::array<std::uint8_t, 4> buses{1U, 0U, 0U, 0U};
    const std::array<bool, 3> rx_seen{true, true, true};
    EXPECT_EQ(ResolveHipPingBusMask(0, known, buses, rx_seen, true), 0x02U);
    EXPECT_EQ(ResolveHipPingBusMask(0, known, buses, rx_seen, false), 0x02U);
  }

  // 2) 冷启动全未知且允许广播：即使 CAN2 已经有大疆轮电机 RX，也不得遮蔽对 CAN1/CAN3 的髋关节发现
  {
    const std::array<bool, 4> known{false, false, false, false};
    const std::array<std::uint8_t, 4> buses{0U, 0U, 0U, 0U};
    const std::array<bool, 3> rx_seen{false, true, false};
    for (std::size_t k = 0; k < 4; ++k) {
      EXPECT_EQ(ResolveHipPingBusMask(k, known, buses, rx_seen, true), 0x07U);
    }
  }

  // 3) 仅 LF/RF 已在 CAN1 发现，CAN2/CAN3 无任何 RX 流量：未知 LR 只在 CAN1 探测，不轰炸空总线
  {
    const std::array<bool, 4> known{true, false, true, false};
    const std::array<std::uint8_t, 4> buses{0U, 0U, 0U, 0U};
    const std::array<bool, 3> rx_seen{true, false, false};
    EXPECT_EQ(ResolveHipPingBusMask(1, known, buses, rx_seen, true), 0x01U);
    EXPECT_EQ(ResolveHipPingBusMask(3, known, buses, rx_seen, true), 0x01U);
  }

  // 4) LF 在 CAN1 发现，同时 CAN2 上观测到 RX（例如轮/另一侧髋在 CAN2）：探测 CAN1|CAN2，仍跳过空 CAN3
  {
    const std::array<bool, 4> known{true, false, false, false};
    const std::array<std::uint8_t, 4> buses{0U, 0U, 0U, 0U};
    const std::array<bool, 3> rx_seen{true, true, false};
    EXPECT_EQ(ResolveHipPingBusMask(1, known, buses, rx_seen, true), 0x03U);
  }

  // 5) 非广播静默模式：未知髋只走已知髋总线（若全未知则 CAN1）
  {
    const std::array<bool, 4> known{false, true, false, false};
    const std::array<std::uint8_t, 4> buses{0U, 2U, 0U, 0U};
    const std::array<bool, 3> rx_seen{true, true, true};
    EXPECT_EQ(ResolveHipPingBusMask(0, known, buses, rx_seen, false), 0x04U);

    const std::array<bool, 4> none_known{false, false, false, false};
    EXPECT_EQ(ResolveHipPingBusMask(0, none_known, buses, rx_seen, false), 0x01U);
  }
}

TEST(HipCanScheduler, UnknownHipsProbeEveryKnownHipBusWithoutRxHint) {
  // Known hip buses remain useful even when no separate RX hint was supplied.
  const std::array<bool, 4> known{false, true, false, true};
  const std::array<std::uint8_t, 4> buses{0U, 1U, 0U, 2U};
  const std::array<bool, 3> rx_seen{false, false, false};
  for (bool broadcast : {false, true}) {
    EXPECT_EQ(ResolveHipPingBusMask(0, known, buses, rx_seen, broadcast), 0x06U);
    EXPECT_EQ(ResolveHipPingBusMask(2, known, buses, rx_seen, broadcast), 0x06U);
    EXPECT_EQ(ResolveHipPingBusMask(1, known, buses, rx_seen, broadcast), 0x02U);
    EXPECT_EQ(ResolveHipPingBusMask(3, known, buses, rx_seen, broadcast), 0x04U);
  }
}

TEST(HipCanScheduler, Can2RearDiscoveryKeepsBothUnknownFrontHipsScheduled) {
  // App order is LF ID5, LR ID3, RF ID4, RR ID2. Only the rear hips are known.
  const std::array<bool, 4> known{false, true, false, true};
  const std::array<std::uint8_t, 4> buses{0U, 1U, 0U, 1U};
  const std::array<bool, 3> rx_seen{false, true, false};
  for (bool broadcast : {false, true}) {
    HipCanScheduler sched;
    std::array<std::uint8_t, 4> masks{};
    std::array<int, 4> counts{};
    for (std::size_t k = 0; k < masks.size(); ++k) {
      masks[k] = ResolveHipPingBusMask(k, known, buses, rx_seen, broadcast);
      ASSERT_EQ(masks[k], 0x02U);
    }
    for (int tick = 0; tick < 16; ++tick) {
      const auto picked = sched.PickForTick(masks);
      AssertNoBusConflict(picked, masks);
      ASSERT_EQ(PopCount(picked), 1);
      for (std::size_t k = 0; k < counts.size(); ++k) {
        if ((picked & (1U << k)) != 0U) {
          ++counts[k];
        }
      }
    }
    for (int count : counts) {
      EXPECT_EQ(count, 4);
    }
  }
}

TEST(HipCanScheduler, InvalidKnownBusCannotHideAValidKnownBus) {
  const std::array<bool, 4> known{true, true, false, false};
  const std::array<std::uint8_t, 4> buses{0xFFU, 1U, 0U, 0U};
  const std::array<bool, 3> rx_seen{false, false, false};
  EXPECT_EQ(ResolveHipPingBusMask(0, known, buses, rx_seen, false), 0x02U);
  EXPECT_EQ(ResolveHipPingBusMask(2, known, buses, rx_seen, true), 0x02U);
  EXPECT_EQ(ResolveHipPingBusMask(4, known, buses, rx_seen, true), 0U);
}

TEST(HipCanScheduler, FirstFailureKeepsPriorityUntilRetryAccepted) {
  HipCanScheduler sched;
  const HipCanScheduler::BusMasks masks{2, 2, 2, 2};
  EXPECT_EQ(sched.SelectForTick(masks), 1U);
  EXPECT_EQ(sched.SelectForTick(masks), 1U);
  sched.CommitAccepted(1U, 0U);
  EXPECT_EQ(sched.SelectForTick(masks), 1U);
  sched.CommitAccepted(1U, 1U);
  EXPECT_EQ(sched.SelectForTick(masks), 2U);
}

TEST(HipCanScheduler, PersistentFailuresYieldToAllCan2Peers) {
  const HipCanScheduler::BusMasks masks{2, 2, 2, 2};
  for (unsigned failures = 0; failures < 16; ++failures) {
    HipCanScheduler sched;
    for (int round = 0; round < 8; ++round) {
      for (std::uint8_t bit = 1U; bit <= 8U; bit <<= 1) {
        ASSERT_EQ(sched.SelectForTick(masks), bit);
        if ((failures & bit) != 0U) {
          sched.CommitAccepted(bit, 0U);
          ASSERT_EQ(sched.SelectForTick(masks), bit);
          sched.CommitAccepted(bit, 0U);
        } else {
          sched.CommitAccepted(bit, bit);
        }
      }
    }
  }
}

TEST(HipCanScheduler, SplitBusesAdvanceIndependentlyOnPartialSuccess) {
  HipCanScheduler sched;
  const HipCanScheduler::BusMasks masks{1, 1, 2, 2};
  EXPECT_EQ(sched.SelectForTick(masks), 0x05U);
  sched.CommitAccepted(0x05U, 0x04U);
  EXPECT_EQ(sched.SelectForTick(masks), 0x09U);
  sched.CommitAccepted(0x09U, 0x08U);
  EXPECT_EQ(sched.SelectForTick(masks), 0x06U);
}

TEST(HipCanScheduler, IdleSpacingUsesLastSuccessfulEnqueuePerBusWithoutCatchUp) {
  HipCanScheduler sched;
  EXPECT_EQ(sched.ReadyIdleBuses(0U, 8U), 7U);
  sched.RecordIdleEnqueue(1, 0U);
  sched.RecordIdleEnqueue(0, 3U);
  EXPECT_EQ(sched.ReadyIdleBuses(7U, 8U), 4U);
  EXPECT_EQ(sched.ReadyIdleBuses(8U, 8U), 6U);
  EXPECT_EQ(sched.ReadyIdleBuses(100U, 8U), 7U);
  sched.RecordIdleEnqueue(1, 100U);
  EXPECT_EQ(sched.ReadyIdleBuses(100U, 8U), 5U);
  EXPECT_EQ(sched.ReadyIdleBuses(107U, 8U), 5U);
  EXPECT_EQ(sched.ReadyIdleBuses(108U, 8U), 7U);
}

TEST(HipCanScheduler, IdleClockWrapAndResetClearRetryAndSpacing) {
  HipCanScheduler sched;
  sched.RecordIdleEnqueue(1, 0xFFFFFFFCU);
  EXPECT_EQ(sched.ReadyIdleBuses(3U, 8U), 5U);
  EXPECT_EQ(sched.ReadyIdleBuses(4U, 8U), 7U);
  sched.RecordIdleEnqueue(1, 4U);
  sched.CommitAccepted(1U, 0U);
  sched.Reset();
  EXPECT_EQ(sched.ReadyIdleBuses(4U, 8U), 7U);
  sched.CommitAccepted(1U, 0U);
  EXPECT_EQ(sched.SelectForTick({2, 2, 2, 2}), 1U);
}
