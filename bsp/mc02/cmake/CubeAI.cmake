# STM32Cube.AI (X-CUBE-AI 10.2 / ST Edge AI Core 2.2) Cortex-M7 集成模块
# 独立于 MC02.ioc 维护，避免 CubeMX 重新生成时触发 syscalls.c 删除 bug。

set(CUBEAI_APP_DIR "${CMAKE_CURRENT_LIST_DIR}/../X-CUBE-AI/App")
set(CUBEAI_RT_DIR "${CMAKE_CURRENT_LIST_DIR}/../Middlewares/ST/AI")

if(NOT EXISTS "${CUBEAI_RT_DIR}/Inc/ai_platform.h")
    set(CUBEAI_RT_DIR "$ENV{HOME}/STM32Cube/Repository/Packs/STMicroelectronics/X-CUBE-AI/10.2.1/Middlewares/ST/AI")
endif()

if(EXISTS "${CUBEAI_RT_DIR}/Lib/NetworkRuntime1020_CM7_GCC.a")
    set(CUBEAI_RUNTIME_LIB "${CUBEAI_RT_DIR}/Lib/NetworkRuntime1020_CM7_GCC.a")
elseif(EXISTS "${CUBEAI_RT_DIR}/Lib/GCC/ARMCortexM7/NetworkRuntime1020_CM7_GCC.a")
    set(CUBEAI_RUNTIME_LIB "${CUBEAI_RT_DIR}/Lib/GCC/ARMCortexM7/NetworkRuntime1020_CM7_GCC.a")
else()
    message(FATAL_ERROR "未找到 NetworkRuntime1020_CM7_GCC.a，请先运行 bsp/mc02/tools/gen_cubeai.sh")
endif()

add_library(cubeai_models STATIC
    "${CUBEAI_APP_DIR}/chassis_actor.c"
    "${CUBEAI_APP_DIR}/chassis_actor_data.c"
    "${CUBEAI_APP_DIR}/chassis_actor_data_params.c"
    "${CUBEAI_APP_DIR}/full_actor.c"
    "${CUBEAI_APP_DIR}/full_actor_data.c"
    "${CUBEAI_APP_DIR}/full_actor_data_params.c"
)

target_include_directories(cubeai_models PUBLIC
    "${CUBEAI_RT_DIR}/Inc"
    "${CUBEAI_APP_DIR}"
)

# 即使在 Debug 构建下也保持 -O2 优化，保证 50 Hz 推理耗时稳定在百微秒级
target_compile_options(cubeai_models PRIVATE -O2 -Wno-unused-parameter -Wno-missing-field-initializers)

target_link_libraries(cubeai_models PUBLIC
    "${CUBEAI_RUNTIME_LIB}"
    m
)

target_link_libraries(${CMAKE_PROJECT_NAME}
    cubeai_models
)
