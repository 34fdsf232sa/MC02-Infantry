cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME MC02)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${CMAKE_CURRENT_LIST_DIR}/../../control/src/five_bar_leg.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../../control/src/lqr_standup_controller.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../../control/src/mahony_ahrs.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../../control/src/rl_chassis_controller.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../../control/src/w8a16_actor.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../../control/src/w8a16_weights_v6_headless.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../../control/src/w8a16_weights_v6_full.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../../drivers/src/bmi088_codec.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../../drivers/src/dji_motor.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../../drivers/src/mit_motor.cpp
)

# 保证 Debug 构建下 W8A16 SIMD 推理引擎与双精度 LQR 起身控制器依然维持 -O2 性能
set_source_files_properties(
    ${CMAKE_CURRENT_LIST_DIR}/../../control/src/w8a16_actor.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../../control/src/lqr_standup_controller.cpp
    PROPERTIES COMPILE_OPTIONS "-O2"
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_CURRENT_LIST_DIR}/../../control/include
    ${CMAKE_CURRENT_LIST_DIR}/../../drivers/include
)

# Add project symbols (macros)
set(MC02_BOOT_SAFE_PROFILE "-1" CACHE STRING "Optional boot-time safe profile index (0..5, -1=disabled)")
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    MC02_BOOT_SAFE_PROFILE=${MC02_BOOT_SAFE_PROFILE}
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# Add LibXR
include(${CMAKE_CURRENT_LIST_DIR}/cmake/LibXR.CMake)

