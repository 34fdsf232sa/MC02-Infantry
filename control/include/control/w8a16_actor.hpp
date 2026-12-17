#pragma once

// MC02 车端强化学习策略 W8A16 纯 C++20 通用推理引擎。
//
// 结构完全等价于训练导出 ONNX（obs_rms 归一化 -> 3 层 ELU 历史编码器 -> 拼接末帧 29D ->
// 4 层 ELU Actor -> tanh 输出 6D 动作），不依赖 ST X-CUBE-AI 运行时库，零堆分配、可主机单测。
// 在 Cortex-M7 (-mcpu=cortex-m7) 下自动启用 SXTB16 + SMLAD SIMD 硬件乘加指令加速。

#include <array>
#include <cstddef>
#include <cstdint>

namespace control {

inline constexpr std::size_t kW8A16FrameDim = 29u;
inline constexpr std::size_t kW8A16ObsDim = 145u;
inline constexpr std::size_t kW8A16LatentDim = 32u;
inline constexpr std::size_t kW8A16ActionDim = 6u;

struct W8A16LinearLayer {
  std::size_t in_dim;
  std::size_t in_padded;
  std::size_t out_dim;
  const std::int8_t* weight;
  const float* scale;
  const float* bias;
};

struct W8A16ActorWeights {
  const char* name;
  const float* obs_mean;
  const float* obs_inv_std;
  W8A16LinearLayer enc0;
  W8A16LinearLayer enc2;
  W8A16LinearLayer enc4;
  W8A16LinearLayer act0;
  W8A16LinearLayer act2;
  W8A16LinearLayer act4;
  W8A16LinearLayer act6;
};

// 执行单步策略前向推理（obs 长度必须为 145），输出 6 维动作 ∈ [-1, 1]。
bool InferW8A16Actor(const W8A16ActorWeights& w, const float* obs, std::size_t obs_dim,
                     std::array<float, kW8A16ActionDim>& action_out);

extern const W8A16ActorWeights kW8A16StandFlatV6Headless;
extern const W8A16ActorWeights kW8A16StandFlatV6Full;

}  // namespace control
