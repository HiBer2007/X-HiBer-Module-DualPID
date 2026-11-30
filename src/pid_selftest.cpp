/**
  * @file       pid_selftest.cpp
  * @brief      自检：用固定增益与同一条反馈曲线，比较本库输出与旧工程公式
  *             （旧公式：P=Kp*e，I+=Ki*e，D=Kd*Δe，逐周期，不做 dt 缩放）
  *
  * 期望：恒定设定值下两者逐拍一致（误差 < 1e-3）。可在固件里调用并把结果
  * 注册到 SWD，也可在 PC 上编译本文件 + pid_static.cpp 直接跑。
  */
#include <cmath>

#include "pid.h"

extern "C" uint8_t PID_selftest(float* max_err)
{
    static pid_type_def pid;
    const float gains[3] = {2.0f, 0.004f, 0.02f};
    const float max_out = 50.0f;
    const float max_iout = 20.0f;
    const float period = 0.001f;
    const float setpoint = 0.7f;

    PID_init(&pid, PID_POSITION, gains, max_out, max_iout);
    PID_set_period(&pid, period);

    float worst = 0.0f;
    float legacy_i = 0.0f;
    /* 旧实现首拍 D 项存在起始踢动（e1 从 0 开始），这里让参考从初始误差起步，
     * 比较的是稳态等价性；LibXR 引擎的反馈微分本来就没有这个踢动。 */
    float legacy_e1 = setpoint - 0.3f * std::sin(0.0f);

    for (int k = 0; k < 2000; k++)
    {
        const float fb = 0.3f * std::sin(static_cast<float>(k) * 0.01f);

        /* 参考实现（旧公式） */
        const float e = setpoint - fb;
        const float p = gains[0] * e;
        legacy_i += gains[1] * e;
        if (legacy_i > max_iout)
        {
            legacy_i = max_iout;
        }
        else if (legacy_i < -max_iout)
        {
            legacy_i = -max_iout;
        }
        const float d = gains[2] * (e - legacy_e1);
        legacy_e1 = e;
        float ref = p + legacy_i + d;
        if (ref > max_out)
        {
            ref = max_out;
        }
        else if (ref < -max_out)
        {
            ref = -max_out;
        }

        const float got = PID_calc(&pid, fb, setpoint);
        const float diff = std::fabs(got - ref);
        if (diff > worst)
        {
            worst = diff;
        }
    }

    if (max_err != nullptr)
    {
        *max_err = worst;
    }
    return (worst < 1.0e-3f) ? 0U : 1U;
}
