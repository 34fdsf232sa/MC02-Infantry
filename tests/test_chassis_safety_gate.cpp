#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

#include "drivers/chassis_safety_gate.hpp"

namespace {

TEST(ChassisSafetyGateTest, SafeElapsedMsHandlesJitterWrapAndStale) {
  EXPECT_EQ(drivers::SafeElapsedMs(10U, 10U), 0U);
  EXPECT_EQ(drivers::SafeElapsedMs(25U, 10U), 15U);
  EXPECT_EQ(drivers::SafeElapsedMs(10U, 12U), 0U);
  EXPECT_EQ(drivers::SafeElapsedMs(10U, 15U), 0U);
  EXPECT_EQ(drivers::SafeElapsedMs(1U, 0xFFFFFFFEU), 3U);
  EXPECT_EQ(drivers::SafeElapsedMs(0U, 0x80000000U), drivers::kStaleElapsedMs);
  EXPECT_EQ(drivers::SafeElapsedMs(10U, 20U), drivers::kStaleElapsedMs);
}

TEST(ChassisSafetyGateTest, DeadmanGateReproducesAndBlocksBtLossAndStaleFrames) {
  drivers::DeadmanGate gate;
  EXPECT_TRUE(gate.ReleaseRequired());

  // 1) 上电/解锁后未松开 L1：直接按住 L1 被拒绝
  EXPECT_FALSE(gate.Evaluate(true, true, true, 1U));
  EXPECT_TRUE(gate.ReleaseRequired());

  // 2) 锁存时计数为 1；相同 cmd_frame_count 下的陈旧 L1=0 帧不可解锁，直到真正收到新帧 (seq=2)
  gate.Latch(1U, true);
  EXPECT_FALSE(gate.Evaluate(true, true, false, 1U));
  EXPECT_TRUE(gate.ReleaseRequired());
  EXPECT_FALSE(gate.Evaluate(true, true, true, 1U));

  EXPECT_FALSE(gate.Evaluate(true, true, false, 2U));
  EXPECT_FALSE(gate.ReleaseRequired());
  EXPECT_TRUE(gate.Evaluate(true, true, true, 3U));

  // 3) 复现 Round 0.5 表 A：t=81ms UART 超时 -> t=90ms 重连按住 -> t=100ms 串口恢复但蓝牙断线 -> t=110ms 蓝牙重连按住 L1
  EXPECT_FALSE(gate.Evaluate(false, false, false, 3U));  // t=81 UART timeout
  EXPECT_TRUE(gate.ReleaseRequired());
  EXPECT_FALSE(gate.Evaluate(true, true, true, 4U));     // t=90 Reconnected, L1 held
  EXPECT_TRUE(gate.ReleaseRequired());
  EXPECT_FALSE(gate.Evaluate(true, false, false, 5U));   // t=100 Fresh UART, Bluetooth absent
  EXPECT_TRUE(gate.ReleaseRequired());                   // 严禁被仅蓝牙断线清除！
  EXPECT_FALSE(gate.Evaluate(true, true, true, 6U));     // t=110 Connected, L1 still held -> BLOCKED!
  EXPECT_TRUE(gate.ReleaseRequired());

  // 只有收到“在线+蓝牙已连+L1真正松开”的新帧后再按下，才允许使能
  EXPECT_FALSE(gate.Evaluate(true, true, false, 7U));
  EXPECT_FALSE(gate.ReleaseRequired());
  EXPECT_TRUE(gate.Evaluate(true, true, true, 8U));
}

TEST(ChassisSafetyGateTest, StopGenerationGateCancelsInFlightStartAndMutation) {
  drivers::StopGenerationGate stop_gen;
  const std::uint32_t captured_before_wait = stop_gen.Capture();
  EXPECT_TRUE(stop_gen.Matches(captured_before_wait));

  // 模拟准备窗口内触发 rl stop
  const std::uint32_t after_stop = stop_gen.Invalidate();
  EXPECT_NE(after_stop, captured_before_wait);
  EXPECT_FALSE(stop_gen.Matches(captured_before_wait));

  // 新的准备周期捕获最新代次后可通过
  const std::uint32_t fresh_capture = stop_gen.Capture();
  EXPECT_TRUE(stop_gen.Matches(fresh_capture));
}

TEST(ChassisSafetyGateTest, StopSerializesFirstPassAndRedundancyPerPhysicalBus) {
  drivers::DisableRetryTracker tracker;
  drivers::HipCanScheduler sched;
  const std::array<std::uint8_t, 4> routes{2, 2, 2, 2};
  std::array<unsigned, 4> count{};
  unsigned tick = 0, attempts = 0, wheels = 0;
  auto hip = [&](std::size_t k, std::size_t bus) {
    EXPECT_EQ(bus, 1U);
    EXPECT_GT(wheels, 0U);
    EXPECT_EQ(++attempts, 1U) << "tick=" << tick;
    EXPECT_EQ(count[k]++, tick / 4);
    return true;
  };
  auto wheel = [&](std::size_t bus) { EXPECT_EQ(bus, 1U); ++wheels; return true; };
  tracker.BeginStopMasks(routes, 2, hip, wheel);
  EXPECT_EQ(attempts, 1U);
  EXPECT_EQ(wheels, 1U);
  for (tick = 1; tick <= 7; ++tick) {
    attempts = 0;
    tracker.BeginStopMasks(routes, 2, hip, wheel);  // repeated request during the same stop
    ASSERT_TRUE(tracker.StepTick(sched, hip, wheel));
    EXPECT_EQ(attempts, 1U);
  }
  for (auto n : count) EXPECT_EQ(n, 2U);
  EXPECT_FALSE(tracker.Active());
  EXPECT_FALSE(tracker.StopIncomplete());
}

TEST(ChassisSafetyGateTest, StopClockWrapCatchupAndDrain) {
  drivers::DisableRetryTracker tracker;
  constexpr auto start = 0xfffffc00U;
  unsigned hips = 0, wheels = 0;
  auto hip = [&](unsigned, unsigned) { ++hips; return true; };
  auto wheel = [&](unsigned) { ++wheels; return true; };
  tracker.BeginAt(start, {2,2,2,2}, 2, hip, wheel);
  EXPECT_EQ(hips, 1U);
  EXPECT_EQ(wheels, 1U);
  for (unsigned us : {0U, 1U, 1999U}) tracker.StepAt(start + us, 2, hip, wheel);
  EXPECT_EQ(hips, 1U);
  for (unsigned us = 2000; us < 10000; us += 100) tracker.StepAt(start + us, 5, hip, wheel);
  EXPECT_EQ(hips, 1U);  // off-bus readiness cannot release CAN2
  EXPECT_EQ(wheels, 1U);
  for (unsigned i = 0; i < 7; ++i) {
    const auto now = start + 10000U + 2000U*i;
    tracker.BeginAt(now, {2,2,2,2}, 2, hip, wheel);
    tracker.StepAt(now, 2, hip, wheel);
    tracker.StepAt(now, 2, hip, wheel);
    EXPECT_EQ(hips, 2U + i);
    EXPECT_FALSE(tracker.StopIncomplete());
    EXPECT_TRUE(tracker.Active());
  }
  tracker.StepAt(start + 24000U, 0, hip, wheel);
  EXPECT_TRUE(tracker.Active());
  tracker.StepAt(start + 26000U, 2, hip, wheel);
  EXPECT_FALSE(tracker.Active());
  EXPECT_FALSE(tracker.StopIncomplete());
  EXPECT_EQ(hips, 8U);
}

TEST(ChassisSafetyGateTest, StopStalledBusDoesNotBlockHealthyBusOrForgetDebt) {
  drivers::DisableRetryTracker tracker;
  std::array<int,3> sent{};
  auto hip = [&](unsigned, unsigned b) { ++sent[b]; return true; };
  auto wheel = [](unsigned) { return true; };
  tracker.BeginAt(0, {3,3,3,3}, 3, hip, wheel);
  for (unsigned us = 2000; us <= 68000; us += 2000) tracker.StepAt(us, 1, hip, wheel);
  EXPECT_TRUE(tracker.Active());
  EXPECT_TRUE(tracker.StopIncomplete());
  EXPECT_EQ(sent[0], 8);
  EXPECT_EQ(sent[1], 1);
  for (unsigned us = 70000; us <= 86000; us += 2000) tracker.StepAt(us, 3, hip, wheel);
  EXPECT_EQ(sent[1], 8);
  EXPECT_FALSE(tracker.Active());
  EXPECT_FALSE(tracker.StopIncomplete());
}

TEST(ChassisSafetyGateTest, StopBringBackAllUnsentRoutesAfterExhaustion) {
  drivers::DisableRetryTracker tracker;
  drivers::HipCanScheduler sched;
  std::array<unsigned, 4> sent{};
  auto hip = [&](unsigned i, unsigned) { ++sent[i]; return true; };
  auto wheel = [](unsigned) { return true; };
  tracker.BeginStopMasks({2,2,2,2}, 2, hip, wheel, 1);
  tracker.StepTick(sched, hip, wheel);
  EXPECT_TRUE(tracker.StopIncomplete());
  EXPECT_FALSE(tracker.Active());
  for (auto route : tracker.UnresolvedHipBusMasks()) EXPECT_EQ(route, 2U);
  sent.fill(0);
  tracker.BeginStopMasks({}, 0, hip, wheel);
  while (tracker.StepTick(sched, hip, wheel)) {}
  for (auto n : sent) EXPECT_EQ(n, 2U);
  EXPECT_FALSE(tracker.StopIncomplete());
}

TEST(ChassisSafetyGateTest, DisableRetryTrackerPreservesPartialKnownMapAndHandlesQueueFull) {
  drivers::HipCanScheduler sched;
  drivers::DisableRetryTracker tracker;

  std::vector<std::pair<std::size_t, std::size_t>> sent_hips;
  std::vector<std::size_t> sent_wheels;
  auto record_hip = [&](std::size_t k, std::size_t bus) {
    sent_hips.emplace_back(k, bus);
    return true;
  };
  auto record_wheel = [&](std::size_t bus) {
    sent_wheels.push_back(bus);
    return true;
  };

  // 1) 仅已知 ID5 (k=0 -> bus 0)，未知 ID3/4/2：绝不可扩展猜发 IDs 3/4/2！
  constexpr std::uint8_t kUnk = drivers::DisableRetryTracker::kUnknownBus;
  tracker.BeginStop({0U, kUnk, kUnk, kUnk}, 0x01U, record_hip, record_wheel);
  EXPECT_EQ(tracker.InitialHipMask(), 0x01U);
  ASSERT_EQ(sent_hips.size(), 1U);
  EXPECT_EQ(sent_hips[0].first, 0U);
  EXPECT_EQ(sent_hips[0].second, 0U);
  ASSERT_EQ(sent_wheels.size(), 1U);
  EXPECT_EQ(sent_wheels[0], 0U);

  while (tracker.StepTick(sched, record_hip, record_wheel)) {
  }
  EXPECT_FALSE(tracker.Active());
  EXPECT_FALSE(tracker.StopIncomplete());
  EXPECT_EQ(tracker.TxFailCount(), 0U);
  ASSERT_EQ(sent_hips.size(), 2U);
  for (const auto& kv : sent_hips) {
    EXPECT_EQ(kv.first, 0U);  // 全程仅操作 k=0 (ID 5)
    EXPECT_EQ(kv.second, 0U);
  }

  // 2) 分总线全映射下队列短暂满载：失败位必须保留并重传，最终完成停机
  sched.Reset();
  sent_hips.clear();
  sent_wheels.clear();
  int hip_attempts = 0;
  auto flaky_hip = [&](std::size_t k, std::size_t bus) {
    ++hip_attempts;
    if (k == 2U && hip_attempts <= 4) {
      return false;  // 首发时 RF 入队失败，需保留并在 StepTick 重试
    }
    sent_hips.emplace_back(k, bus);
    return true;
  };
  tracker.BeginStop({0U, 0U, 1U, 1U}, 0x03U, flaky_hip, record_wheel, 16U);
  EXPECT_TRUE(tracker.Active());
  EXPECT_GE(tracker.TxFailCount(), 1U);
  while (tracker.StepTick(sched, flaky_hip, record_wheel)) {
  }
  EXPECT_FALSE(tracker.Active());
  EXPECT_FALSE(tracker.StopIncomplete());

  // 3) 持续队列满载超时：必须锁存 StopIncomplete() 并在后续一次干净 BeginStop 后清除
  sched.Reset();
  auto always_fail_hip = [](std::size_t, std::size_t) { return false; };
  auto always_fail_wheel = [](std::size_t) { return false; };
  tracker.BeginStop({0U, kUnk, kUnk, kUnk}, 0x01U, always_fail_hip, always_fail_wheel, 3U);
  while (tracker.StepTick(sched, always_fail_hip, always_fail_wheel)) {
  }
  EXPECT_FALSE(tracker.Active());
  EXPECT_TRUE(tracker.StopIncomplete());
  EXPECT_GT(tracker.TxFailCount(), 4U);

  tracker.BeginStop({0U, kUnk, kUnk, kUnk}, 0x01U, record_hip, record_wheel, 8U);
  while (tracker.StepTick(sched, record_hip, record_wheel)) {
  }
  EXPECT_FALSE(tracker.StopIncomplete());
}

TEST(ChassisSafetyGateTest, DisableRetryTrackerPreservesUnresolvedRoutesOnMissingFeedback) {
  constexpr std::uint8_t kUnk = drivers::DisableRetryTracker::kUnknownBus;
  drivers::HipCanScheduler sched;
  drivers::DisableRetryTracker tracker;

  auto always_fail_hip = [](std::size_t, std::size_t) { return false; };
  auto always_fail_wheel = [](std::size_t) { return false; };

  tracker.BeginStop({1U, kUnk, kUnk, kUnk}, 0x04U, always_fail_hip, always_fail_wheel, 3U);
  while (tracker.StepTick(sched, always_fail_hip, always_fail_wheel)) {
  }
  EXPECT_FALSE(tracker.Active());
  EXPECT_TRUE(tracker.StopIncomplete());
  EXPECT_TRUE(tracker.HasUnresolved());
  EXPECT_EQ(tracker.UnresolvedHipBusMasks()[0], 0x02U);
  EXPECT_EQ(tracker.UnresolvedWheelBusMask(), 0x04U);

  // 二次 stop 时反馈丢失（传入空路由）：绝不可丢失 unresolved 目的地，仍必须重发 (0, bus1) 与 wheel bus2
  sched.Reset();
  std::vector<std::pair<std::size_t, std::size_t>> attempted_hips;
  std::vector<std::size_t> attempted_wheels;
  auto fail_and_log_hip = [&](std::size_t k, std::size_t bus) {
    attempted_hips.emplace_back(k, bus);
    return false;
  };
  auto fail_and_log_wheel = [&](std::size_t bus) {
    attempted_wheels.push_back(bus);
    return false;
  };
  tracker.BeginStop({kUnk, kUnk, kUnk, kUnk}, 0x00U, fail_and_log_hip, fail_and_log_wheel, 3U);
  EXPECT_TRUE(tracker.StopIncomplete());
  while (tracker.StepTick(sched, fail_and_log_hip, fail_and_log_wheel)) {
  }
  EXPECT_TRUE(tracker.StopIncomplete());
  ASSERT_FALSE(attempted_hips.empty());
  for (const auto& kv : attempted_hips) {
    EXPECT_EQ(kv.first, 0U);
    EXPECT_EQ(kv.second, 1U);
  }
  ASSERT_FALSE(attempted_wheels.empty());
  for (std::size_t b : attempted_wheels) {
    EXPECT_EQ(b, 2U);
  }

  // 第三次 stop 反馈仍空，一旦 exact unresolved 总线发送成功才允许清 stop_incomplete
  sched.Reset();
  std::vector<std::pair<std::size_t, std::size_t>> ok_hips;
  std::vector<std::size_t> ok_wheels;
  auto ok_hip = [&](std::size_t k, std::size_t bus) {
    ok_hips.emplace_back(k, bus);
    return true;
  };
  auto ok_wheel = [&](std::size_t bus) {
    ok_wheels.push_back(bus);
    return true;
  };
  tracker.BeginStop({kUnk, kUnk, kUnk, kUnk}, 0x00U, ok_hip, ok_wheel, 6U);
  while (tracker.StepTick(sched, ok_hip, ok_wheel)) {
  }
  EXPECT_FALSE(tracker.Active());
  EXPECT_FALSE(tracker.StopIncomplete());
  EXPECT_FALSE(tracker.HasUnresolved());
  ASSERT_EQ(ok_hips.size(), 2U);
  for (const auto& kv : ok_hips) {
    EXPECT_EQ(kv.first, 0U);
    EXPECT_EQ(kv.second, 1U);
  }
  ASSERT_EQ(ok_wheels.size(), 2U);
  for (std::size_t b : ok_wheels) {
    EXPECT_EQ(b, 2U);
  }
}

TEST(ChassisSafetyGateTest, DisableRetryTrackerPreservesRoutesMidRetryAndChangedFeedback) {
  constexpr std::uint8_t kUnk = drivers::DisableRetryTracker::kUnknownBus;
  drivers::HipCanScheduler sched;
  drivers::DisableRetryTracker tracker;

  // (a) 重试中途收到空路由 BeginStop：未完成总线必须保留并最终清零
  int fail_n = 0;
  auto fail_once_hip = [&](std::size_t, std::size_t) {
    ++fail_n;
    return fail_n > 2;
  };
  auto always_ok_wheel = [](std::size_t) { return true; };
  std::vector<std::pair<std::size_t, std::size_t>> mid_hips;
  auto record_hip = [&](std::size_t k, std::size_t bus) {
    mid_hips.emplace_back(k, bus);
    return true;
  };

  tracker.BeginStop({0U, kUnk, kUnk, kUnk}, 0x01U, fail_once_hip, always_ok_wheel, 6U);
  EXPECT_TRUE(tracker.Active());
  EXPECT_EQ(tracker.UnresolvedHipBusMasks()[0], 0x01U);
  tracker.BeginStop({kUnk, kUnk, kUnk, kUnk}, 0x00U, record_hip, always_ok_wheel, 6U);
  while (tracker.StepTick(sched, record_hip, always_ok_wheel)) {
  }
  EXPECT_FALSE(tracker.StopIncomplete());
  ASSERT_EQ(mid_hips.size(), 2U);
  for (const auto& kv : mid_hips) {
    EXPECT_EQ(kv.first, 0U);
    EXPECT_EQ(kv.second, 0U);
  }

  // (b) bus0 失败耗尽后，反馈跳变至 bus1：必须同时覆盖 bus0 与 bus1，且仅当两端均成功才清除
  sched.Reset();
  auto always_fail_hip = [](std::size_t, std::size_t) { return false; };
  auto always_fail_wheel = [](std::size_t) { return false; };
  tracker.BeginStop({0U, kUnk, kUnk, kUnk}, 0x01U, always_fail_hip, always_fail_wheel, 3U);
  while (tracker.StepTick(sched, always_fail_hip, always_fail_wheel)) {
  }
  EXPECT_TRUE(tracker.StopIncomplete());

  sched.Reset();
  std::uint8_t seen_hip_buses = 0U;
  std::uint8_t seen_wheel_buses = 0U;
  auto only_bus1_ok_hip = [&](std::size_t k, std::size_t bus) {
    if (k == 0U && bus < 3U) {
      seen_hip_buses = static_cast<std::uint8_t>(seen_hip_buses | (1U << bus));
    }
    return bus == 1U;
  };
  auto only_bus1_ok_wheel = [&](std::size_t bus) {
    if (bus < 3U) {
      seen_wheel_buses = static_cast<std::uint8_t>(seen_wheel_buses | (1U << bus));
    }
    return bus == 1U;
  };
  tracker.BeginStop({1U, kUnk, kUnk, kUnk}, 0x02U, only_bus1_ok_hip, only_bus1_ok_wheel, 3U);
  while (tracker.StepTick(sched, only_bus1_ok_hip, only_bus1_ok_wheel)) {
  }
  EXPECT_EQ(seen_hip_buses, 0x03U);
  EXPECT_EQ(seen_wheel_buses, 0x03U);
  EXPECT_TRUE(tracker.StopIncomplete());
  EXPECT_EQ(tracker.UnresolvedHipBusMasks()[0], 0x01U);
  EXPECT_EQ(tracker.UnresolvedWheelBusMask(), 0x01U);

  sched.Reset();
  auto all_ok_hip = [](std::size_t, std::size_t) { return true; };
  auto all_ok_wheel = [](std::size_t) { return true; };
  tracker.BeginStop({1U, kUnk, kUnk, kUnk}, 0x02U, all_ok_hip, all_ok_wheel, 6U);
  while (tracker.StepTick(sched, all_ok_hip, all_ok_wheel)) {
  }
  EXPECT_FALSE(tracker.StopIncomplete());
  EXPECT_FALSE(tracker.HasUnresolved());
}

TEST(ChassisSafetyGateTest, WarmupFeedbackGateRequiresPostEnableFreshRxForAllFourHips) {
  drivers::WarmupFeedbackGate gate;
  EXPECT_EQ(gate.EnabledMask(), 0U);
  EXPECT_EQ(gate.BaselineValidMask(), 0U);
  EXPECT_EQ(gate.ConfirmedMask(), 0U);
  EXPECT_FALSE(gate.AllHipsConfirmed());

  const std::array<std::uint8_t, 4> buses{0U, 0U, 1U, 1U};
  for (std::size_t k = 0; k < 4U; ++k) {
    gate.OnHipEnabled(k, buses[k], true, 1U);
  }
  EXPECT_EQ(gate.EnabledMask(), 0x0FU);
  EXPECT_EQ(gate.BaselineValidMask(), 0x0FU);

  // 1) Frozen RX count (1U) must not confirm any hip
  for (std::size_t k = 0; k < 4U; ++k) {
    gate.ObserveHipFeedback(k, true, buses[k], 1U);
  }
  EXPECT_EQ(gate.ConfirmedMask(), 0U);
  EXPECT_FALSE(gate.AllHipsConfirmed());

  // 2) Incremented count on wrong bus must not confirm
  gate.ObserveHipFeedback(0U, true, 1U, 2U);
  EXPECT_EQ(gate.ConfirmedMask(), 0U);
  EXPECT_FALSE(gate.AllHipsConfirmed());

  // 3) Incremented count with invalid/fault state must not confirm
  gate.ObserveHipFeedback(0U, false, buses[0], 2U);
  EXPECT_EQ(gate.ConfirmedMask(), 0U);
  EXPECT_FALSE(gate.AllHipsConfirmed());

  // 4) First 3 hips confirm on matching bus; 4th still pending
  for (std::size_t k = 0; k < 3U; ++k) {
    gate.ObserveHipFeedback(k, true, buses[k], 2U);
  }
  EXPECT_EQ(gate.ConfirmedMask(), 0x07U);
  EXPECT_FALSE(gate.AllHipsConfirmed());

  // 5) Wrong-bus later observation clears confirmation until matching-bus valid feedback returns
  gate.ObserveHipFeedback(0U, true, 2U, 3U);
  EXPECT_EQ(gate.ConfirmedMask(), 0x06U);
  gate.ObserveHipFeedback(0U, true, buses[0], 4U);
  EXPECT_EQ(gate.ConfirmedMask(), 0x07U);

  // 6) All 4 confirm on matching bus
  gate.ObserveHipFeedback(3U, true, buses[3], 2U);
  EXPECT_EQ(gate.ConfirmedMask(), 0x0FU);
  EXPECT_TRUE(gate.AllHipsConfirmed());

  // 7) Fail closed when baseline is missing or expected_bus is out of range, and handle wraparound
  gate.Reset();
  EXPECT_EQ(gate.EnabledMask(), 0U);
  EXPECT_EQ(gate.BaselineValidMask(), 0U);
  EXPECT_EQ(gate.ConfirmedMask(), 0U);

  gate.OnHipEnabled(0U, 0U, false, 99U);
  gate.OnHipEnabled(1U, 3U, true, 10U);
  gate.OnHipEnabled(2U, 1U, true, 0xFFFFFFFFU);
  gate.OnHipEnabled(3U, 2U, true, 0U);

  EXPECT_EQ(gate.EnabledMask(), 0x0FU);
  EXPECT_EQ(gate.BaselineValidMask(), 0x0CU);

  gate.ObserveHipFeedback(0U, true, 0U, 100U);
  gate.ObserveHipFeedback(1U, true, 3U, 11U);
  gate.ObserveHipFeedback(2U, true, 1U, 0U);
  gate.ObserveHipFeedback(3U, true, 2U, 1U);
  EXPECT_EQ(gate.ConfirmedMask(), 0x0CU);
  EXPECT_FALSE(gate.AllHipsConfirmed());

  // Re-enabling failed-baseline hips with valid post-enqueue baselines allows confirmation
  gate.OnHipEnabled(0U, 0U, true, 100U);
  gate.OnHipEnabled(1U, 0U, true, 11U);
  gate.ObserveHipFeedback(0U, true, 0U, 101U);
  gate.ObserveHipFeedback(1U, true, 0U, 12U);
  EXPECT_EQ(gate.BaselineValidMask(), 0x0FU);
  EXPECT_EQ(gate.ConfirmedMask(), 0x0FU);
  EXPECT_TRUE(gate.AllHipsConfirmed());
}

}  // namespace
