/* SPDX-License-Identifier: LGPL-3.0-or-later */
/**
 * @file    selftest_main.cpp
 * @brief    PC 端自检：编译 src 的实现文件直接运行。
 *            同时走两层：C++ 权威层（XH::PID::v1::Controller）与
 *            C ABI 转接层（XH_PID_v1_*），两层结果必须一致。
 *
 * 构建（MinGW 示例；LibXR 引擎头用到 <concepts>，需要 C++20）：
 *   g++ -std=c++20 -O2 -Wall -Wextra -DLIBXR_DEFAULT_SCALAR=float \
 *       -I include -I <X-HiBer-OS>/Interface/include \
 *       -I <libxr>/src/core -I <libxr>/src/utils \
 *       tests/selftest_main.cpp src/xh_pid_c.cpp src/xh_pid_static.cpp \
 *       src/xh_pid_selftest.cpp src/xh_pid_common.cpp -o selftest
 */
#include <cstdio>

#include "xh_pid.hpp"

int main()
{
    /* C++ 权威层直调 */
    float max_err_cpp = 0.0f;
    const XH_Status st_cpp = XH::PID::v1::Controller::Selftest(&max_err_cpp);

    /* C ABI 转接层（浅转接，结果应与权威层一致） */
    float max_err_c = 0.0f;
    const XH_Status st_c = XH_PID_v1_Selftest(&max_err_c);

    std::printf("X-HiBer-Module-DualPID selftest (impl=%s, ver=%s)\n",
                XH_PID_v1_IsDynamic() ? "dynamic" : "static", XH::PID::v1::Version());
    std::printf("cpp layer : max |ours - legacy| = %.6g, status = %d\n",
                static_cast<double>(max_err_cpp), static_cast<int>(st_cpp));
    std::printf("c abi     : max |ours - legacy| = %.6g, status = %d\n",
                static_cast<double>(max_err_c), static_cast<int>(st_c));

    /* 内存接口冒烟：两层各取一次（无 xhiber_ccm 时退化为普通堆） */
    void *probe_cpp = XH::PID::v1::Alloc(sizeof(XH_PID_v1_Controller));
    void *probe_c = XH_PID_v1_Alloc(sizeof(XH_PID_v1_Controller));
    std::printf("Alloc/Free probe: cpp %s, c abi %s\n",
                probe_cpp != nullptr ? "ok" : "FAILED",
                probe_c != nullptr ? "ok" : "FAILED");
    XH::PID::v1::Free(probe_cpp);
    XH_PID_v1_Free(probe_c);

    const bool pass = (st_cpp == XH_STATUS_OK) && (st_c == XH_STATUS_OK) &&
                      (probe_cpp != nullptr) && (probe_c != nullptr);
    std::printf("%s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
