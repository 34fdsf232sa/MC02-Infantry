cmake_minimum_required(VERSION 3.22)
project(MC02Infantry LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# control/：纯算法层，固件和主机单测共用同一份源码
add_library(control STATIC
  control/src/five_bar_leg.cpp
  control/src/lqr_standup_controller.cpp
  control/src/mahony_ahrs.cpp
  control/src/rl_chassis_controller.cpp
  control/src/w8a16_actor.cpp
  control/src/w8a16_weights_v6_headless.cpp
  control/src/w8a16_weights_v6_full.cpp
)
target_include_directories(control PUBLIC control/include)
target_compile_options(control PRIVATE -Wall -Wextra -Wpedantic -Wdouble-promotion -Wshadow)

# drivers/：外设协议编解码（CAN 帧打包/解包），同样无硬件依赖
add_library(drivers STATIC
  drivers/src/bmi088_codec.cpp
  drivers/src/dji_motor.cpp
  drivers/src/mit_motor.cpp
)
target_include_directories(drivers PUBLIC drivers/include)
target_compile_options(drivers PRIVATE -Wall -Wextra -Wpedantic -Wdouble-promotion -Wshadow -Wconversion)

# 主机单测（固件交叉编译时关闭）
option(MC02_BUILD_TESTS "Build host unit tests" ON)
if(MC02_BUILD_TESTS AND NOT CMAKE_CROSSCOMPILING)
  enable_testing()
  find_package(GTest REQUIRED)
  add_executable(control_tests
    tests/test_five_bar_leg.cpp
    tests/test_hip_floor.cpp
    tests/test_mit_motor.cpp
    tests/test_hip_can_scheduler.cpp
    tests/test_chassis_safety_gate.cpp
    tests/test_can_monitor.cpp
    tests/test_dji_and_bmi088.cpp
    tests/test_mahony_ahrs.cpp
    tests/test_w8a16_actor.cpp
    tests/test_lqr_standup_controller.cpp
    tests/test_rl_chassis_controller.cpp
    tests/test_ds5_telemetry_protocol.cpp
  )
  target_include_directories(control_tests PRIVATE tests bsp/mc02/User)
  target_link_libraries(control_tests PRIVATE control drivers GTest::gtest GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(control_tests)
endif()
