/**
  * @file       pid_dynamic.cpp
  * @brief      PID 实现（Debug 预设）：基于 LibXR::PID，增益运行期可变并注册到 SWD
  */
#include <cstdio>

#include "pid.h"
#include "pid_engine.hpp"

#if defined(XH_PID_WITH_SWD)
#include "xh_swd.h"
#endif

namespace
{
uint16_t g_pid_auto_index = 0U;
}

extern "C" void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out,
                         fp32 max_iout)
{
    if ((pid == nullptr) || (PID == nullptr))
    {
        return;
    }

    pid->mode = mode;
    pid->period = 0.001f; /* 默认 1 ms，2 ms 循环请调用 PID_set_period */
    pid->swd_registered = 0U;
    xh::pid_engine::Construct(pid, PID[0], PID[1], PID[2], max_out, max_iout);

#if defined(XH_PID_WITH_SWD)
    /* 把 Kp/Ki/Kd（旧工程单位）作为一条可写记录注册给上位机 */
    char auto_name[XH_SWD_NAME_LEN];
    const char *reg_name = pid->name;
    if ((reg_name == nullptr) || (reg_name[0] == '\0'))
    {
        std::snprintf(auto_name, sizeof(auto_name), "pid_%u",
                      static_cast<unsigned int>(++g_pid_auto_index));
        reg_name = auto_name;
    }
    pid->swd_registered =
        (xh_swd_register_f32(reg_name, &pid->Kp, 3, 1) == 0) ? 1U : 0U;
#else
    (void)pid->name;
#endif
}

extern "C" fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set)
{
    if (pid == nullptr)
    {
        return 0.0f;
    }

    /* 上位机直接改 Kp/Ki/Kd 后，本周期立即生效 */
    if ((pid->Kp != pid->applied_kp) || (pid->Ki != pid->applied_ki) ||
        (pid->Kd != pid->applied_kd))
    {
        xh::pid_engine::ApplyGains(pid);
    }

    return xh::pid_engine::Calc(pid, ref, set);
}

extern "C" void PID_clear(pid_type_def *pid)
{
    if ((pid != nullptr) && (pid->engine_ready != 0U))
    {
        xh::pid_engine::Get(pid)->Reset();
        xh::pid_engine::ResetMirror(pid);
    }
}

extern "C" void PID_set_period(pid_type_def *pid, fp32 period)
{
    if (pid == nullptr)
    {
        return;
    }

    pid->period = (period > 0.0f) ? period : 0.001f;
    if (pid->engine_ready != 0U)
    {
        xh::pid_engine::Construct(pid, pid->Kp, pid->Ki, pid->Kd, pid->max_out, pid->max_iout);
    }
}

extern "C" uint8_t PID_set_gains(pid_type_def *pid, fp32 kp, fp32 ki, fp32 kd)
{
    if (pid == nullptr)
    {
        return 0U;
    }

    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    xh::pid_engine::ApplyGains(pid);
    return 1U;
}

extern "C" uint8_t PID_set_limits(pid_type_def *pid, fp32 max_out, fp32 max_iout)
{
    if (pid == nullptr)
    {
        return 0U;
    }

    pid->max_out = max_out;
    pid->max_iout = max_iout;
    xh::pid_engine::ApplyLimits(pid);
    return 1U;
}

extern "C" void PID_set_integral(pid_type_def *pid, fp32 iout)
{
    if ((pid == nullptr) || (pid->engine_ready == 0U))
    {
        return;
    }

    LibXR::PID<float> *engine = xh::pid_engine::Get(pid);
    const float i_gain = engine->I();
    if (i_gain > 1.0e-6f)
    {
        engine->SetIntegralError(iout / i_gain);
        pid->Iout = iout;
    }
}

extern "C" void PID_set_name(pid_type_def *pid, const char *name)
{
    if (pid != nullptr)
    {
        pid->name = name;
    }
}

extern "C" uint8_t PID_is_dynamic(void)
{
    return 1U;
}
