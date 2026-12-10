#pragma once

// MC02 车端 v4-6dof（20 导轮无气弹簧）全车强化学习策略 W8A16 纯 C++20 推理引擎。
//
// 结构完全等价于训练导出 ONNX（obs_rms 归一化 -> 3 层 ELU 历史编码器 -> 拼接末帧 29D ->
// 4 层 ELU Actor -> tanh 输出 6D 动作），不依赖 ST X-CUBE-AI 运行时库，零堆分配、可主机单测。
// 在 Cortex-M7 (-mcpu=cortex-m7) 下自动启用 SXTB16 + SMLAD SIMD 硬件乘加指令加速。

#include <array>
#include <cstddef>
#include <cstdint>

#include "control/rl_chassis_controller.hpp"

namespace control {

inline constexpr std::size_t kFullActorV4FrameDim = 29;
inline constexpr std::size_t kFullActorV4ObsDim = 145;
inline constexpr std::size_t kFullActorV4LatentDim = 32;

// 执行单步 v4-6dof 策略前向推理（obs 长度必须为 145），输出 6 维动作 ∈ [-1, 1]。
bool InferFullActorV4(const float* obs, std::size_t obs_dim,
                      std::array<float, kRlActionDim>& action_out);

namespace full_actor_v4_weights {

extern const float kObsMean[kFullActorV4ObsDim];
extern const float kObsInvStd[kFullActorV4ObsDim];

extern const std::int8_t kWeight_enc0[256u * 148u];
extern const float kScale_enc0[256];
extern const float kBias_enc0[256];

extern const std::int8_t kWeight_enc2[128u * 256u];
extern const float kScale_enc2[128];
extern const float kBias_enc2[128];

extern const std::int8_t kWeight_enc4[32u * 128u];
extern const float kScale_enc4[32];
extern const float kBias_enc4[32];

extern const std::int8_t kWeight_act0[512u * 64u];
extern const float kScale_act0[512];
extern const float kBias_act0[512];

extern const std::int8_t kWeight_act2[256u * 512u];
extern const float kScale_act2[256];
extern const float kBias_act2[256];

extern const std::int8_t kWeight_act4[128u * 256u];
extern const float kScale_act4[128];
extern const float kBias_act4[128];

extern const std::int8_t kWeight_act6[6u * 128u];
extern const float kScale_act6[6];
extern const float kBias_act6[6];

}  // namespace full_actor_v4_weights

}  // namespace control
