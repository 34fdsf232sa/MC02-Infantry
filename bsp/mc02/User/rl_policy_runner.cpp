#include "rl_policy_runner.hpp"

#include <cstring>

#include "ai_platform.h"
#include "chassis_actor.h"
#include "chassis_actor_data.h"
#include "chassis_actor_data_params.h"
#include "full_actor.h"
#include "full_actor_data.h"
#include "full_actor_data_params.h"
#include "main.h"

namespace mc02_rl {
namespace {

// 激活缓冲区驻留在零等待 DTCMRAM（32 字节对齐，总计 2 x 1.5 KiB = 3 KiB）
alignas(32) ai_u8 g_chassis_activations[AI_CHASSIS_ACTOR_DATA_ACTIVATIONS_SIZE];
alignas(32) ai_u8 g_full_activations[AI_FULL_ACTOR_DATA_ACTIVATIONS_SIZE];

std::uint32_t CyclesToUs(std::uint32_t cycles) {
  const std::uint32_t mhz = SystemCoreClock / 1000000UL;
  if (mhz == 0U) {
    return 0U;
  }
  return (cycles + (mhz / 2U)) / mhz;
}

}  // namespace

bool RlPolicyRunner::Init() {
  const bool ok_c = InitChassis();
  const bool ok_f = InitFull();
  return ok_c && ok_f;
}

bool RlPolicyRunner::InitChassis() {
  if (chassis_handle_ != nullptr) {
    ai_chassis_actor_destroy(static_cast<ai_handle>(chassis_handle_));
    chassis_handle_ = nullptr;
  }
  chassis_stats_ = PolicyStats{};

  ai_handle net = AI_HANDLE_NULL;
  const ai_handle act_addrs[] = {AI_HANDLE_PTR(g_chassis_activations)};
  const ai_error err = ai_chassis_actor_create_and_init(&net, act_addrs, nullptr);
  if (err.type != AI_ERROR_NONE || net == AI_HANDLE_NULL) {
    chassis_stats_.last_err_type = static_cast<std::int32_t>(err.type);
    chassis_stats_.last_err_code = static_cast<std::int32_t>(err.code);
    return false;
  }

  ai_buffer* in_buf = ai_chassis_actor_inputs_get(net, nullptr);
  ai_buffer* out_buf = ai_chassis_actor_outputs_get(net, nullptr);
  if (in_buf == nullptr || out_buf == nullptr || in_buf[0].data == nullptr ||
      out_buf[0].data == nullptr) {
    ai_chassis_actor_destroy(net);
    return false;
  }

  chassis_handle_ = static_cast<void*>(net);
  chassis_in_ = static_cast<void*>(in_buf);
  chassis_out_ = static_cast<void*>(out_buf);
  chassis_stats_.initialized = true;
  return true;
}

bool RlPolicyRunner::InitFull() {
  if (full_handle_ != nullptr) {
    ai_full_actor_destroy(static_cast<ai_handle>(full_handle_));
    full_handle_ = nullptr;
  }
  full_stats_ = PolicyStats{};

  ai_handle net = AI_HANDLE_NULL;
  const ai_handle act_addrs[] = {AI_HANDLE_PTR(g_full_activations)};
  const ai_error err = ai_full_actor_create_and_init(&net, act_addrs, nullptr);
  if (err.type != AI_ERROR_NONE || net == AI_HANDLE_NULL) {
    full_stats_.last_err_type = static_cast<std::int32_t>(err.type);
    full_stats_.last_err_code = static_cast<std::int32_t>(err.code);
    return false;
  }

  ai_buffer* in_buf = ai_full_actor_inputs_get(net, nullptr);
  ai_buffer* out_buf = ai_full_actor_outputs_get(net, nullptr);
  if (in_buf == nullptr || out_buf == nullptr || in_buf[0].data == nullptr ||
      out_buf[0].data == nullptr) {
    ai_full_actor_destroy(net);
    return false;
  }

  full_handle_ = static_cast<void*>(net);
  full_in_ = static_cast<void*>(in_buf);
  full_out_ = static_cast<void*>(out_buf);
  full_stats_.initialized = true;
  return true;
}

bool RlPolicyRunner::Ready(control::RlModelKind kind) const {
  return kind == control::RlModelKind::kFullVehicle ? full_stats_.initialized
                                                    : chassis_stats_.initialized;
}

const PolicyStats& RlPolicyRunner::Stats(control::RlModelKind kind) const {
  return kind == control::RlModelKind::kFullVehicle ? full_stats_ : chassis_stats_;
}

void RlPolicyRunner::ResetStats() {
  chassis_stats_.run_count = 0;
  chassis_stats_.fail_count = 0;
  chassis_stats_.last_us = 0;
  chassis_stats_.max_us = 0;
  full_stats_.run_count = 0;
  full_stats_.fail_count = 0;
  full_stats_.last_us = 0;
  full_stats_.max_us = 0;
}

bool RlPolicyRunner::Infer(control::RlModelKind kind, const float* obs, std::size_t obs_dim,
                           std::array<float, control::kRlActionDim>& action_out) {
  if (obs == nullptr) {
    return false;
  }

  if (kind == control::RlModelKind::kFullVehicle) {
    if (!full_stats_.initialized || obs_dim != AI_FULL_ACTOR_IN_1_SIZE) {
      ++full_stats_.fail_count;
      return false;
    }
    auto* in_buf = static_cast<ai_buffer*>(full_in_);
    auto* out_buf = static_cast<ai_buffer*>(full_out_);
    // ST Edge AI allocate-inputs 模式：直接拷贝到激活区内的输入张量地址，不可篡改 data 指针
    std::memcpy(in_buf[0].data, obs, AI_FULL_ACTOR_IN_1_SIZE_BYTES);

    const std::uint32_t c0 = DWT->CYCCNT;
    const ai_i32 batch =
        ai_full_actor_run(static_cast<ai_handle>(full_handle_), in_buf, out_buf);
    const std::uint32_t dt_us = CyclesToUs(DWT->CYCCNT - c0);

    if (batch != 1) {
      const ai_error err = ai_full_actor_get_error(static_cast<ai_handle>(full_handle_));
      full_stats_.last_err_type = static_cast<std::int32_t>(err.type);
      full_stats_.last_err_code = static_cast<std::int32_t>(err.code);
      ++full_stats_.fail_count;
      return false;
    }

    std::memcpy(action_out.data(), out_buf[0].data, AI_FULL_ACTOR_OUT_1_SIZE_BYTES);
    ++full_stats_.run_count;
    full_stats_.last_us = dt_us;
    if (dt_us > full_stats_.max_us) {
      full_stats_.max_us = dt_us;
    }
    return true;
  }

  if (!chassis_stats_.initialized || obs_dim != AI_CHASSIS_ACTOR_IN_1_SIZE) {
    ++chassis_stats_.fail_count;
    return false;
  }
  auto* in_buf = static_cast<ai_buffer*>(chassis_in_);
  auto* out_buf = static_cast<ai_buffer*>(chassis_out_);
  std::memcpy(in_buf[0].data, obs, AI_CHASSIS_ACTOR_IN_1_SIZE_BYTES);

  const std::uint32_t c0 = DWT->CYCCNT;
  const ai_i32 batch =
      ai_chassis_actor_run(static_cast<ai_handle>(chassis_handle_), in_buf, out_buf);
  const std::uint32_t dt_us = CyclesToUs(DWT->CYCCNT - c0);

  if (batch != 1) {
    const ai_error err = ai_chassis_actor_get_error(static_cast<ai_handle>(chassis_handle_));
    chassis_stats_.last_err_type = static_cast<std::int32_t>(err.type);
    chassis_stats_.last_err_code = static_cast<std::int32_t>(err.code);
    ++chassis_stats_.fail_count;
    return false;
  }

  std::memcpy(action_out.data(), out_buf[0].data, AI_CHASSIS_ACTOR_OUT_1_SIZE_BYTES);
  ++chassis_stats_.run_count;
  chassis_stats_.last_us = dt_us;
  if (dt_us > chassis_stats_.max_us) {
    chassis_stats_.max_us = dt_us;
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

  // 构造水平直立静止状态观测用于确定性基准测试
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
  std::array<float, control::kRlMaxObsDim> obs{};
  for (std::size_t h = 0; h < control::kRlHistoryLen; ++h) {
    std::memcpy(obs.data() + h * fdim, frame.data(), fdim * sizeof(float));
  }

  std::uint64_t sum_us = 0;
  std::uint32_t min_us = 0xFFFFFFFFU;
  std::uint32_t max_us = 0;
  for (std::uint32_t i = 0; i < iterations; ++i) {
    if (!Infer(kind, obs.data(), fdim * control::kRlHistoryLen, res.sample_action)) {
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
