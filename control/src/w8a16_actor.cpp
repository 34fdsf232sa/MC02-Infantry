#include "control/w8a16_actor.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace control {
namespace {

constexpr float kObsNormClip = 10.0f;
constexpr float kActQuantMax = 16384.0f;
constexpr std::size_t kMaxWidth = 512u;

// 静态对齐缓冲（共 ~4.6 KiB），避免占用 FreeRTOS 任务栈空间或触发动态分配
struct ScratchBuffers {
  alignas(32) float obs_norm[152]{};
  alignas(32) float buf_a[kMaxWidth]{};
  alignas(32) float buf_b[kMaxWidth]{};
  alignas(32) float actor_in[64]{};
  alignas(32) std::int16_t q_act[kMaxWidth]{};
};

ScratchBuffers g_scratch{};

inline float ClampF(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

inline float EluF(float x) {
  return x > 0.0f ? x : (std::exp(x) - 1.0f);
}

// 量化单层输入向量至 int16 [-16384, +16384]，返回还原比例 x_scale（尾部零填充至 4 的倍数）
float QuantizeInputInt16(const float* x, std::size_t in_dim, std::size_t in_padded,
                         std::int16_t* q_out) {
  float x_max = 1e-8f;
  for (std::size_t i = 0; i < in_dim; ++i) {
    const float v = std::isfinite(x[i]) ? x[i] : 0.0f;
    const float a = std::fabs(v);
    if (a > x_max) {
      x_max = a;
    }
  }
  const float sx = x_max / kActQuantMax;
  const float inv_sx = kActQuantMax / x_max;
  for (std::size_t i = 0; i < in_dim; ++i) {
    const float v = std::isfinite(x[i]) ? x[i] : 0.0f;
    const float qf = ClampF(std::nearbyint(v * inv_sx), -kActQuantMax, kActQuantMax);
    q_out[i] = static_cast<std::int16_t>(qf);
  }
  for (std::size_t i = in_dim; i < in_padded; ++i) {
    q_out[i] = 0;
  }
  return sx;
}

inline std::int32_t DotI8I16(const std::int8_t* w_row, const std::int16_t* x_q,
                             std::size_t in_padded) {
  std::int32_t acc = 0;
#if defined(__ARM_FEATURE_DSP) && (__ARM_FEATURE_DSP == 1) && defined(__GNUC__)
  for (std::size_t c = 0; c < in_padded; c += 4u) {
    std::uint32_t w_pack = 0U;
    std::uint32_t p01 = 0U;
    std::uint32_t p23 = 0U;
    std::memcpy(&w_pack, w_row + c, sizeof(w_pack));
    std::memcpy(&p01, x_q + c, sizeof(p01));
    std::memcpy(&p23, x_q + c + 2u, sizeof(p23));

    std::uint32_t w_even = 0U;
    std::uint32_t w_odd = 0U;
    std::uint32_t x_even = 0U;
    std::uint32_t x_odd = 0U;
    __asm__("sxtb16 %0, %1" : "=r"(w_even) : "r"(w_pack));
    __asm__("sxtb16 %0, %1, ror #8" : "=r"(w_odd) : "r"(w_pack));
    __asm__("pkhbt %0, %1, %2, lsl #16" : "=r"(x_even) : "r"(p01), "r"(p23));
    __asm__("pkhtb %0, %1, %2, asr #16" : "=r"(x_odd) : "r"(p23), "r"(p01));
    __asm__("smlad %0, %1, %2, %0" : "+r"(acc) : "r"(w_even), "r"(x_even));
    __asm__("smlad %0, %1, %2, %0" : "+r"(acc) : "r"(w_odd), "r"(x_odd));
  }
#else
  for (std::size_t c = 0; c < in_padded; c += 4u) {
    acc += static_cast<std::int32_t>(w_row[c]) * static_cast<std::int32_t>(x_q[c]);
    acc += static_cast<std::int32_t>(w_row[c + 1u]) * static_cast<std::int32_t>(x_q[c + 1u]);
    acc += static_cast<std::int32_t>(w_row[c + 2u]) * static_cast<std::int32_t>(x_q[c + 2u]);
    acc += static_cast<std::int32_t>(w_row[c + 3u]) * static_cast<std::int32_t>(x_q[c + 3u]);
  }
#endif
  return acc;
}

template <bool ApplyElu>
bool LinearW8A16(const float* x, const W8A16LinearLayer& layer, float* out) {
  if (layer.weight == nullptr || layer.scale == nullptr || layer.bias == nullptr ||
      layer.in_padded > kMaxWidth || layer.out_dim > kMaxWidth || (layer.in_padded % 4u) != 0u) {
    return false;
  }
  const float sx = QuantizeInputInt16(x, layer.in_dim, layer.in_padded, g_scratch.q_act);
  for (std::size_t r = 0; r < layer.out_dim; ++r) {
    const std::int8_t* w_row = layer.weight + r * layer.in_padded;
    const std::int32_t acc = DotI8I16(w_row, g_scratch.q_act, layer.in_padded);
    const float y = static_cast<float>(acc) * (sx * layer.scale[r]) + layer.bias[r];
    out[r] = ApplyElu ? EluF(y) : y;
  }
  return true;
}

}  // namespace

bool InferW8A16Actor(const W8A16ActorWeights& w, const float* obs, std::size_t obs_dim,
                     std::array<float, kW8A16ActionDim>& action_out) {
  if (obs == nullptr || obs_dim != kW8A16ObsDim || w.obs_mean == nullptr || w.obs_inv_std == nullptr) {
    return false;
  }

  // 1) 在线 obs_rms 归一化并限幅至 [-10, 10]
  for (std::size_t i = 0; i < kW8A16ObsDim; ++i) {
    const float raw = std::isfinite(obs[i]) ? obs[i] : 0.0f;
    const float normed = (raw - w.obs_mean[i]) * w.obs_inv_std[i];
    g_scratch.obs_norm[i] = ClampF(std::isfinite(normed) ? normed : 0.0f, -kObsNormClip, kObsNormClip);
  }

  // 2) 3 层 ELU 历史编码器: 145(pad 148) -> 256 -> 128 -> 32
  if (!LinearW8A16<true>(g_scratch.obs_norm, w.enc0, g_scratch.buf_a) ||
      !LinearW8A16<true>(g_scratch.buf_a, w.enc2, g_scratch.buf_b) ||
      !LinearW8A16<false>(g_scratch.buf_b, w.enc4, g_scratch.buf_a)) {
    return false;
  }

  // 3) 拼接最新一帧 29D 归一化观测 + 32D 潜变量 = 61D (pad 64)
  std::memcpy(g_scratch.actor_in, g_scratch.obs_norm + (kW8A16ObsDim - kW8A16FrameDim),
              kW8A16FrameDim * sizeof(float));
  std::memcpy(g_scratch.actor_in + kW8A16FrameDim, g_scratch.buf_a,
              kW8A16LatentDim * sizeof(float));

  // 4) 4 层 Actor MLP: 61(pad 64) -> 512 -> 256 -> 128 -> 6 + tanh
  if (!LinearW8A16<true>(g_scratch.actor_in, w.act0, g_scratch.buf_a) ||
      !LinearW8A16<true>(g_scratch.buf_a, w.act2, g_scratch.buf_b) ||
      !LinearW8A16<true>(g_scratch.buf_b, w.act4, g_scratch.buf_a) ||
      !LinearW8A16<false>(g_scratch.buf_a, w.act6, g_scratch.buf_b)) {
    return false;
  }

  for (std::size_t i = 0; i < kW8A16ActionDim; ++i) {
    const float act = std::tanh(g_scratch.buf_b[i]);
    if (!std::isfinite(act)) {
      return false;
    }
    action_out[i] = ClampF(act, -1.0f, 1.0f);
  }
  return true;
}

}  // namespace control
