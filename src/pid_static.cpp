/**
  * @file       pid_static.cpp
  * @brief      PID 实现（Release 预设）：基于 LibXR::PID，增益初始化后固定
  */
#include "pid.h"
#include "pid_engine.hpp"

extern "C" void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out,
                         fp32 max_iout)
{
    if ((pid == nullptr) || (PID == nullptr))
    {
        return;
    }

    pid->mode = mode;
    pid->period = 0.001f;
    pid->swd_registered = 0U;
    xh::pid_engine::Construct(pid, PID[0], PID[1], PID[2], max_out, max_iout);
}

extern "C" fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set)
{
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
    (void)pid;
    (void)kp;
    (void)ki;
    (void)kd;
    return 0U; /* Release：参数固定 */
}

extern "C" uint8_t PID_set_limits(pid_type_def *pid, fp32 max_out, fp32 max_iout)
{
    (void)pid;
    (void)max_out;
    (void)max_iout;
    return 0U;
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
    (void)pid;
    (void)name;
}

extern "C" uint8_t PID_is_dynamic(void)
{
    return 0U;
}
