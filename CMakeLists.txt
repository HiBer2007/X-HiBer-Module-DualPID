cmake_minimum_required(VERSION 3.22)
project(xh_dual_pid LANGUAGES C CXX)

option(XH_PID_WITH_SWD "Debug 实现是否把增益注册到 SWD 变量表" ON)

if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(XH_PID_IMPL src/pid_dynamic.cpp)
    message(STATUS "xh_dual_pid: dynamic implementation (Debug, LibXR::PID engine)")
else()
    set(XH_PID_IMPL src/pid_static.cpp)
    message(STATUS "xh_dual_pid: static implementation (LibXR::PID engine)")
endif()

add_library(xh_dual_pid STATIC ${XH_PID_IMPL} src/pid_selftest.cpp)
target_include_directories(xh_dual_pid PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(xh_dual_pid PUBLIC cxx_std_20)

# 引擎来自 LibXR（头文件实现）
if(TARGET xr)
    target_link_libraries(xh_dual_pid PUBLIC xr)
endif()

if(CMAKE_BUILD_TYPE STREQUAL "Debug" AND XH_PID_WITH_SWD)
    if(NOT TARGET xh_swd_vars)
        message(FATAL_ERROR "Debug 构建需要 xh_swd_vars；如需关闭注册请传 -DXH_PID_WITH_SWD=OFF")
    endif()
    target_compile_definitions(xh_dual_pid PRIVATE XH_PID_WITH_SWD=1)
    target_link_libraries(xh_dual_pid PUBLIC xh_swd_vars)
endif()