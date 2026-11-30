cmake_minimum_required(VERSION 3.22)
project(xr_dual_pid LANGUAGES C CXX)

# 同一套接口，两份实现：
#   Debug   -> src/pid_dynamic.cpp  运行期可变增益 + SWD 注册
#   Release -> src/pid_static.cpp   初始化后固定
set(XR_PID_WITH_SWD ON CACHE BOOL "Debug 实现是否注册到 SWD 变量表")

if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(XR_PID_IMPL src/pid_dynamic.cpp)
    message(STATUS "xr_dual_pid: dynamic implementation (Debug)")
else()
    set(XR_PID_IMPL src/pid_static.cpp)
    message(STATUS "xr_dual_pid: static implementation")
endif()

add_library(xr_dual_pid STATIC ${XR_PID_IMPL})
target_include_directories(xr_dual_pid PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(XR_PID_WITH_SWD AND CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_definitions(xr_dual_pid PRIVATE XR_PID_WITH_SWD=1)
    target_link_libraries(xr_dual_pid PUBLIC xr_swd_vars)
endif()