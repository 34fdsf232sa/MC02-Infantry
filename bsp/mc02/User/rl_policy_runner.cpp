#include "rl_policy_runner.hpp"

#include <cstring>

#include "control/w8a16_actor.hpp"
#include "main.h"

namespace mc02_rl {
namespace {

void EnableDwtCycleCounter() {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  // Cortex-M7 may boot with DWT locked, so unlock before enabling CYCCNT.
  DWT->LAR = 0xC5ACCE55UL;
  __DSB();
  __ISB();
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  __DSB();
  __ISB();
}

std::uint32_t CyclesToUs(std::uint32_t cycles) {
  const std::uint32_t mhz = SystemCoreClock / 1000000UL;
  if (mhz == 0U) {
    return 0U;
  }
  return (cycles + (mhz / 2U)) / mhz;
}

}  // namespace

bool RlPolicyRunner::Init() {
  EnableDwtCycleCounter();
  chassis_stats_ = PolicyStats{};
  chassis_stats_.initialized = true;
  full_stats_ = PolicyStats{};
  full_stats_.initialized = true;
  return true;
}

bool RlPolicyRunner::Ready(control::RlModelKind kind) const {
  switch (kind) {
    case control::RlModelKind::kChassisOnly:
      return chassis_stats_.initialized;
    case control::RlModelKind::kFullVehicle:
      return full_stats_.initialized;
    case control::RlModelKind::kLegacy25D:
      return false;
  }
  return false;
}

const PolicyStats& RlPolicyRunner::Stats(control::RlModelKind kind) const {
  static const PolicyStats kUninitialized{};
  switch (kind) {
    case control::RlModelKind::kChassisOnly:
      return chassis_stats_;
    case control::RlModelKind::kFullVehicle:
      return full_stats_;
    case control::RlModelKind::kLegacy25D:
      return kUninitialized;
  }
  return kUninitialized;
}

void RlPolicyRunner::ResetStats() {
  chassis_stats_.run_count = 0;
  chassis_stats_.fail_count = 0;
  chassis_stats_.last_us = 0;
  chassis_stats_.max_us = 0;
  chassis_stats_.last_err_type = 0;
  chassis_stats_.last_err_code = 0;

  full_stats_.run_count = 0;
  full_stats_.fail_count = 0;
  full_stats_.last_us = 0;
  full_stats_.max_us = 0;
  full_stats_.last_err_type = 0;
  full_stats_.last_err_code = 0;
}

bool RlPolicyRunner::Infer(control::RlModelKind kind, const float* obs, std::size_t obs_dim,
                           std::array<float, control::kRlActionDim>& action_out) {
  if (obs == nullptr) {
    return false;
  }

  const control::W8A16ActorWeights* weights = nullptr;
  PolicyStats* stats = nullptr;
  if (kind == control::RlModelKind::kChassisOnly) {
    weights = &control::kW8A16StandFlatV6Headless;
    stats = &chassis_stats_;
  } else if (kind == control::RlModelKind::kFullVehicle) {
    weights = &control::kW8A16StandFlatV6Full;
    stats = &full_stats_;
  } else {
    return false;
  }

  if (!stats->initialized || obs_dim != control::kW8A16ObsDim) {
    ++stats->fail_count;
    return false;
  }

  if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0U ||
      (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
    EnableDwtCycleCounter();
  }
  const std::uint32_t c0 = DWT->CYCCNT;
  const bool ok = control::InferW8A16Actor(*weights, obs, obs_dim, action_out);
  const std::uint32_t dt_us = CyclesToUs(DWT->CYCCNT - c0);

  if (!ok) {
    stats->last_err_type = -1;
    stats->last_err_code = -1;
    ++stats->fail_count;
    return false;
  }

  ++stats->run_count;
  stats->last_us = dt_us;
  if (dt_us > stats->max_us) {
    stats->max_us = dt_us;
  }
  return true;
}

bool RlPolicyRunner::InferCallback(void* ctx, const float* obs, std::size_t obs_dim,
                                   std::array<float, control::kRlActionDim>& action_out) {
  auto* binding = static_cast<CallbackBinding*>(ctx);
  if (binding == nullptr || binding->runner == nullptr) {
    return false;
  }
  return binding->runner->Infer(binding->kind, obs, obs_dim, action_out);
}

PolicyBenchResult RlPolicyRunner::Benchmark(control::RlModelKind kind,
                                            std::uint32_t iterations) {
  PolicyBenchResult res{};
  if (!Ready(kind) || iterations == 0U) {
    return res;
  }

  // 构造 145D (5 x 29D) 水平直立静止状态观测用于确定性基准测试
  const auto preset = control::PresetRlChassisParams(kind);
  control::RlChassisController temp_ctrl(preset);
  control::RlChassisState st{};
  st.up_in_body = {0.0f, 0.0f, 1.0f};
  st.q_hip = preset.nom_hips;
  st.imu_online = true;
  st.hips_online = true;
  st.wheels_online = true;
  control::RlChassisCommand cmd{};

  std::array<float, control::kRlFullFrameDim> frame{};
  const std::array<float, control::kRlActionDim> zero_act{};
  const std::size_t fdim = temp_ctrl.BuildSingleFrame(st, cmd, zero_act, frame);
  if (fdim != control::kW8A16FrameDim ||
      (fdim * control::kRlHistoryLen) != control::kW8A16ObsDim) {
    return res;
  }

  std::array<float, control::kW8A16ObsDim> obs{};
  for (std::size_t h = 0; h < control::kRlHistoryLen; ++h) {
    std::memcpy(obs.data() + h * fdim, frame.data(), fdim * sizeof(float));
  }

  std::uint64_t sum_us = 0;
  std::uint32_t min_us = 0xFFFFFFFFU;
  std::uint32_t max_us = 0;
  for (std::uint32_t i = 0; i < iterations; ++i) {
    if (!Infer(kind, obs.data(), control::kW8A16ObsDim, res.sample_action)) {
      return res;
    }
    const std::uint32_t u = Stats(kind).last_us;
    sum_us += u;
    if (u < min_us) min_us = u;
    if (u > max_us) max_us = u;
  }

  res.ok = true;
  res.iterations = iterations;
  res.min_us = min_us;
  res.avg_us = static_cast<std::uint32_t>(sum_us / iterations);
  res.max_us = max_us;
  return res;
}

}  // namespace mc02_rl
