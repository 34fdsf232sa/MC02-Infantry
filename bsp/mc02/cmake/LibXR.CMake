set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# LibXR
set(LIBXR_SYSTEM FreeRTOS)
set(LIBXR_DRIVER st)
set(XROBOT_MODULES_DIR ${CMAKE_CURRENT_SOURCE_DIR}/Modules)
# 使用仓库根目录锁定的子模块，而不是代码生成器默认的 Middlewares/Third_Party/LibXR
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/libxr ${CMAKE_BINARY_DIR}/libxr)

# Apply the H7 DLC encoding fix to a build-local copy, not the pinned submodule.
find_program(MC02_PATCH_EXECUTABLE patch REQUIRED)
get_target_property(_xr_sources xr SOURCES)
set(_xr_canfd_sources ${_xr_sources})
list(FILTER _xr_canfd_sources INCLUDE REGEX "/driver/st/stm32_canfd\\.cpp$")
list(LENGTH _xr_canfd_sources _xr_canfd_count)
if(NOT _xr_canfd_count EQUAL 1)
    message(FATAL_ERROR "Expected one LibXR STM32 FDCAN source")
endif()
list(GET _xr_canfd_sources 0 _xr_canfd_source)
set(_xr_canfd_patch "${CMAKE_CURRENT_LIST_DIR}/libxr-h7-fdcan-dlc.patch")
set(_xr_canfd_patched "${CMAKE_CURRENT_BINARY_DIR}/libxr/stm32_canfd_mc02.cpp")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${_xr_canfd_source}" "${_xr_canfd_patch}")
execute_process(
    COMMAND "${MC02_PATCH_EXECUTABLE}" --batch --forward --fuzz=0
            --output "${_xr_canfd_patched}" "${_xr_canfd_source}" "${_xr_canfd_patch}"
    COMMAND_ERROR_IS_FATAL ANY
)
list(REMOVE_ITEM _xr_sources "${_xr_canfd_source}")
set_property(TARGET xr PROPERTY SOURCES ${_xr_sources})
target_sources(xr PRIVATE "${_xr_canfd_patched}")

target_link_libraries(xr
    PUBLIC stm32cubemx
)
target_compile_features(xr PUBLIC cxx_std_20)

set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES
    CXX_STANDARD 20
    CXX_STANDARD_REQUIRED ON
)

target_include_directories(xr
    PUBLIC $<TARGET_PROPERTY:stm32cubemx,INTERFACE_INCLUDE_DIRECTORIES>
    PUBLIC Core/Inc
    PUBLIC User
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    PUBLIC $<TARGET_PROPERTY:xr,INTERFACE_INCLUDE_DIRECTORIES>
    PUBLIC User
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
    xr
)

file(
    GLOB LIBXR_USER_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/User/*.cpp")


target_sources(${CMAKE_PROJECT_NAME}
    PRIVATE ${LIBXR_USER_SOURCES}
)

if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Og)
    target_compile_options(xr PRIVATE -O2)
    if(TARGET FreeRTOS)
        target_compile_options(FreeRTOS PRIVATE -O2)
    endif()

    if(TARGET STM32_Drivers)
        target_compile_options(STM32_Drivers PRIVATE -O2)
    endif()

    if(TARGET USB_Device_Library)
        target_compile_options(USB_Device_Library PRIVATE -O2)
    endif()
endif()
