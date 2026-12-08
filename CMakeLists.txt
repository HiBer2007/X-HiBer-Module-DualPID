# SPDX-License-Identifier: LGPL-3.0-or-later
# -----------------------------------------------------------------------------
# X-HiBer-Module-DualPID
#
# 双实现 PID 闭环控制模块库：C++ 权威实现（XH::PID::v1::Controller，
# xh_pid.hpp）+ extern "C" 浅转接（XH_PID_v1_*，src/xh_pid_c.cpp）。
# 计算内核 LibXR::PID（声明式引擎依赖）；同一组 Controller 方法符号由
# 两种实现之一编译（XH_PID_IMPL 选择）：
#   dynamic   增益运行期可变，可注册进 SWD 变量表（X-HiBer-Driver-SWDVars）
#   static    增益初始化后固定，SetGains/SetLimits 返回 XH_STATUS_NOT_SUPPORT
#
# 依赖：X-HiBer-OS（xh_def.h 状态码，必须先 add_subdirectory）
#       LibXR（引擎头文件；target xr 或 -DXH_PID_LIBXR_DIR=<LibXR 源码根>）
# 可选：X-HiBer-CCM（XH_PID_v1_Alloc/Free 走 CCM 池，无则退化普通堆）
#       X-HiBer-Driver-SWDVars（dynamic + XH_PID_WITH_SWD）
# 用法：
#   add_subdirectory(submodules/X-HiBer-OS)
#   add_subdirectory(submodules/X-HiBer-Module-DualPID)
#   target_link_libraries(app PRIVATE xhiber_pid)
# -----------------------------------------------------------------------------
cmake_minimum_required(VERSION 3.20)

project(X-HiBer-Module-DualPID VERSION 0.1.0 LANGUAGES C CXX)

set(XH_PID_LIB_TYPE "STATIC" CACHE STRING "X-HiBer-Module-DualPID library type: STATIC or OBJECT")
set_property(CACHE XH_PID_LIB_TYPE PROPERTY STRINGS STATIC OBJECT)

set(XH_PID_IMPL "static" CACHE STRING "PID implementation: dynamic or static")
set_property(CACHE XH_PID_IMPL PROPERTY STRINGS dynamic static)

option(XH_PID_WITH_SWD "dynamic 实现是否把增益注册到 SWD 变量表" ON)

set(XH_PID_C_STANDARD 23)
set(XH_PID_CXX_STANDARD 17)

if(NOT XH_PID_LIB_TYPE MATCHES "^(STATIC|OBJECT)$")
    message(FATAL_ERROR "X-HiBer-Module-DualPID: XH_PID_LIB_TYPE must be STATIC or OBJECT")
endif()

if(NOT XH_PID_IMPL MATCHES "^(dynamic|static)$")
    message(FATAL_ERROR "X-HiBer-Module-DualPID: XH_PID_IMPL must be dynamic or static")
endif()

# -----------------------------------------------------------------------------
# 硬依赖：X-HiBer-OS（公开错误码 XH_Status 来自其 xh_def.h）
# -----------------------------------------------------------------------------
if(TARGET xhiber_os)
    # 家族统一入口：业务与其余库链接 xhiber_os
else()
    message(FATAL_ERROR
        "X-HiBer-Module-DualPID: 找不到 CMake 目标 'xhiber_os'。\n"
        "  本库的公开错误码来自 X-HiBer-OS 的 xh_def.h（XH_Status）。\n"
        "  请在 add_subdirectory(X-HiBer-Module-DualPID) **之前**先：\n"
        "    add_subdirectory(submodules/X-HiBer-OS)")
endif()

# -----------------------------------------------------------------------------
# 引擎依赖：LibXR::PID（声明式，两种解析方式任选其一）
#   a) 宿主工程先 add_subdirectory(LibXR)，本库链接其目标（默认目标名 xr）；
#   b) 或 -DXH_PID_LIBXR_DIR=<LibXR 源码根目录>，本库自建 INTERFACE 目标
#      提供 pid.hpp 所需的包含路径与编译宏（LIBXR_DEFAULT_SCALAR）。
# -----------------------------------------------------------------------------
set(XH_PID_LIBXR_TARGET "xr" CACHE STRING "LibXR CMake target to link against")
set(XH_PID_LIBXR_DIR "" CACHE PATH "LibXR source root (engine headers; used when no LibXR target exists)")
set(XH_PID_LIBXR_SCALAR "float" CACHE STRING "LibXR 默认标量类型（仅 XH_PID_LIBXR_DIR 方式使用）")

if(TARGET ${XH_PID_LIBXR_TARGET})
    set(XH_PID_LIBXR_LINK ${XH_PID_LIBXR_TARGET})
else()
    if(NOT XH_PID_LIBXR_DIR)
        message(FATAL_ERROR
            "X-HiBer-Module-DualPID: 计算内核是 LibXR::PID，需要 LibXR 头文件。\n"
            "  两种方式任选其一：\n"
            "    a) 在 add_subdirectory(X-HiBer-Module-DualPID) **之前**先\n"
            "       add_subdirectory(<path>/libxr libxr)，LibXR 目标默认名 'xr'；\n"
            "    b) 或 -DXH_PID_LIBXR_DIR=<LibXR 源码根目录>（需包含 src/utils/pid.hpp）。\n"
            "  LibXR 是引擎声明式依赖，不是可选功能。")
    endif()
    if(NOT EXISTS "${XH_PID_LIBXR_DIR}/src/utils/pid.hpp")
        message(FATAL_ERROR
            "X-HiBer-Module-DualPID: XH_PID_LIBXR_DIR='${XH_PID_LIBXR_DIR}' 不像是 LibXR 源码根目录"
            "（找不到 src/utils/pid.hpp）")
    endif()

    add_library(xh_pid_libxr INTERFACE)
    target_include_directories(xh_pid_libxr INTERFACE
        ${XH_PID_LIBXR_DIR}/src/core
        ${XH_PID_LIBXR_DIR}/src/utils
    )
    target_compile_definitions(xh_pid_libxr INTERFACE
        LIBXR_DEFAULT_SCALAR=${XH_PID_LIBXR_SCALAR}
    )
    # LibXR 引擎头（libxr_def.hpp 使用 <concepts>）要求 C++20；家族基线 C++17，
    # 本库源码经该依赖的 compile feature 自动抬升（与 X-HiBer-OS libxr 后端同法）
    target_compile_features(xh_pid_libxr INTERFACE cxx_std_20)
    set(XH_PID_LIBXR_LINK xh_pid_libxr)
endif()

# -----------------------------------------------------------------------------
# 库本体
# -----------------------------------------------------------------------------
if(XH_PID_IMPL STREQUAL "dynamic")
    set(XH_PID_IMPL_SRC ${CMAKE_CURRENT_SOURCE_DIR}/src/xh_pid_dynamic.cpp)
else()
    set(XH_PID_IMPL_SRC ${CMAKE_CURRENT_SOURCE_DIR}/src/xh_pid_static.cpp)
endif()

add_library(xhiber_pid ${XH_PID_LIB_TYPE}
    ${XH_PID_IMPL_SRC}
    ${CMAKE_CURRENT_SOURCE_DIR}/src/xh_pid_c.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/xh_pid_selftest.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/xh_pid_common.cpp
)
add_library(XH::pid ALIAS xhiber_pid)

target_include_directories(xhiber_pid PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(xhiber_pid PUBLIC xhiber_os ${XH_PID_LIBXR_LINK})

set_target_properties(xhiber_pid PROPERTIES
    C_STANDARD ${XH_PID_C_STANDARD}
    C_STANDARD_REQUIRED ON
    CXX_STANDARD ${XH_PID_CXX_STANDARD}
    CXX_STANDARD_REQUIRED ON
    POSITION_INDEPENDENT_CODE OFF
)

target_compile_definitions(xhiber_pid PUBLIC
    XH_PID_VERSION_STRING_VALUE="${PROJECT_VERSION}"
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(xhiber_pid PRIVATE -Wall -Wextra)
endif()

# 可选依赖：X-HiBer-CCM（XH_PID_v1_Alloc/Free 走 CCM 池；无则退化普通堆）
if(TARGET xhiber_ccm)
    target_link_libraries(xhiber_pid PRIVATE xhiber_ccm)
    target_compile_definitions(xhiber_pid PRIVATE XH_PID_WITH_CCM=1)
    message(STATUS "X-HiBer-Module-DualPID: XH_PID_v1_Alloc/Free -> X-HiBer-CCM")
endif()

# dynamic 实现的可选 SWD 注册
if(XH_PID_IMPL STREQUAL "dynamic" AND XH_PID_WITH_SWD)
    if(NOT TARGET xh_swd_vars)
        message(FATAL_ERROR
            "X-HiBer-Module-DualPID: XH_PID_IMPL=dynamic 且 XH_PID_WITH_SWD=ON 需要 xh_swd_vars"
            "（X-HiBer-Driver-SWDVars）；如需关闭注册请传 -DXH_PID_WITH_SWD=OFF")
    endif()
    target_compile_definitions(xhiber_pid PRIVATE XH_PID_WITH_SWD=1)
    target_link_libraries(xhiber_pid PUBLIC xh_swd_vars)
endif()

message(STATUS "X-HiBer-Module-DualPID: type = ${XH_PID_LIB_TYPE}, impl = ${XH_PID_IMPL}")
