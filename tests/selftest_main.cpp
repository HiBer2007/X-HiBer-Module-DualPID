/* SPDX-License-Identifier: LGPL-3.0-or-later */
/**
 * @file    selftest_main.cpp
 * @brief    PC 端自检：编译 src 的实现文件直接运行。
 *
 * 构建（MinGW 示例；LibXR 引擎头用到 <concepts>，需要 C++20）：
 *   g++ -std=c++20 -O2 -Wall -Wextra -DLIBXR_DEFAULT_SCALAR=float \
 *       -I include -I <X-HiBer-OS>/Interface/include \
 *       -I <libxr>/src/core -I <libxr>/src/utils \
 *       tests/selftest_main.cpp src/xh_pid_static.cpp src/xh_pid_selftest.cpp \
 *       src/xh_pid_common.cpp -o selftest
 */
#include <cstdio>

#include "xh_pid.h"

int main()
{
    float max_err = 0.0f;
    const XH_Status st = XH_PID_v1_Selftest(&max_err);
    std::printf("X-HiBer-Module-DualPID selftest (impl=%s, ver=%s)\n",
                XH_PID_v1_IsDynamic() ? "dynamic" : "static", XH_PID_v1_Version());
    std::printf("PID selftest: max |ours - legacy| = %.6g\n",
                static_cast<double>(max_err));

    /* 内存接口冒烟：无 xhiber_ccm 时退化为普通堆 */
    void *probe = XH_PID_v1_Alloc(sizeof(XH_PID_v1_Controller));
    std::printf("Alloc/Free probe: %s\n", probe != nullptr ? "ok" : "FAILED");
    XH_PID_v1_Free(probe);

    const bool pass = (st == XH_STATUS_OK) && (probe != nullptr);
    std::printf("%s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
