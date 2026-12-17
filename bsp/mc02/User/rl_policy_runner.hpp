#pragma once

// 双策略网络封装器（W8A16 纯 C++20 引擎 + Cortex-M7 硬浮点 + DWT 微秒计时）：
//   1. v6_headless  (kW8A16StandFlatV6Headless, 145D -> 6D, 0N 无气弹簧)
//   2. v6_full      (kW8A16StandFlatV6Full,     145D -> 6D, 0N 无气弹簧)

#include <array>
#include <cstddef>
#include <cstdint>

#include "control/rl_chassis_controller.hpp"

namespace mc02_rl {

struct PolicyStats {
  bool initialized = false;
  std::uint32_t run_count = 0;
  std::uint32_t fail_count = 0;
  std::uint32_t last_us = 0;
  std::uint32_t max_us = 0;
  std::int32_t last_err_type = 0;
  std::int32_t last_err_code = 0;
};

struct PolicyBenchResult {
  bool ok = false;
  std::uint32_t iterations = 0;
  std::uint32_t min_us = 0;
  std::uint32_t avg_us = 0;
  std::uint32_t max_us = 0;
  std::array<float, control::kRlActionDim> sample_action{};
};

class RlPolicyRunner {
 public:
  RlPolicyRunner() = default;

  bool Init();

  bool Ready(control::RlModelKind kind) const;

  // 执行单次前向推理（输入长度必须为 145 = 5 x 29D）
  bool Infer(control::RlModelKind kind, const float* obs, std::size_t obs_dim,
             std::array<float, control::kRlActionDim>& action_out);

  // 供 control::RlChassisController 直接绑定的静态回调桥接
  struct CallbackBinding {
    RlPolicyRunner* runner = nullptr;
    control::RlModelKind kind = control::RlModelKind::kChassisOnly;
  };
  static bool InferCallback(void* ctx, const float* obs, std::size_t obs_dim,
                            std::array<float, control::kRlActionDim>& action_out);

  const PolicyStats& Stats(control::RlModelKind kind) const;
  void ResetStats();

  // 使用确定性测试输入运行 N 次推理基准测试（仅应在底盘未使能时由 CLI 调用）
  PolicyBenchResult Benchmark(control::RlModelKind kind, std::uint32_t iterations = 100);

 private:
  PolicyStats chassis_stats_{};
  PolicyStats full_stats_{};
};

}  // namespace mc02_rl
