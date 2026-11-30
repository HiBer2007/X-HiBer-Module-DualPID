/**
  * @file       selftest_main.cpp
  * @brief      PC 端自检：编译 pid_static.cpp + pid_selftest.cpp 直接运行
  *
  * 构建（MinGW 示例）：
  *   g++ -std=c++20 -O2 -DLIBXR_DEFAULT_SCALAR=float -DLIBXR_SINGLE_CORE=1 \
  *       -I include -I <balance_robot>/modules/common/include \
  *       -I <libxr>/src/core -I <libxr>/src/utils \
  *       tests/selftest_main.cpp src/pid_static.cpp src/pid_selftest.cpp -o selftest
  */
#include <cstdio>

extern "C" unsigned char PID_selftest(float* max_err);

int main()
{
    float max_err = 0.0f;
    const unsigned char failed = PID_selftest(&max_err);
    std::printf("PID selftest: max |ours - legacy| = %.6g rad\n", static_cast<double>(max_err));
    std::printf("%s\n", failed == 0U ? "PASS" : "FAIL");
    return failed == 0U ? 0 : 1;
}
