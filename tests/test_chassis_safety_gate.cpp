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

}  // namespace
