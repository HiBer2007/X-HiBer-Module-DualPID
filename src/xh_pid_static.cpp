/* SPDX-License-Identifier: LGPL-3.0-or-later */
/**
 * @file       xh_pid_static.cpp
 * @brief      PID 实现（static 预设）：基于 LibXR::PID，增益初始化后固定。
 */
#include "pid_engine.hpp"
#include "xh_pid.h"

extern "C" XH_Status XH_PID_v1_Init(XH_PID_v1_Controller *pid, XH_PID_v1_Mode mode,
                                    const float PID[3], float max_out, float max_iout)
{
    if ((pid == nullptr) || (PID == nullptr))
    {
        return XH_STATUS_PTR_NULL;
    }

    pid->mode = static_cast<int32_t>(mode);
    pid->period = 0.001f;
    pid->swd_registered = 0U;
    xh::pid_engine::Construct(pid, PID[0], PID[1], PID[2], max_out, max_iout);
    return XH_STATUS_OK;
}

extern "C" float XH_PID_v1_Calc(XH_PID_v1_Controller *pid, float ref, float set)
{
    return xh::pid_engine::Calc(pid, ref, set);
}

extern "C" void XH_PID_v1_Clear(XH_PID_v1_Controller *pid)
{
    if ((pid != nullptr) && (pid->engine_ready != 0U))
    {
        xh::pid_engine::Get(pid)->Reset();
        xh::pid_engine::ResetMirror(pid);
    }
}

extern "C" XH_Status XH_PID_v1_SetPeriod(XH_PID_v1_Controller *pid, float period)
{
    if (pid == nullptr)
    {
        return XH_STATUS_PTR_NULL;
    }

    pid->period = (period > 0.0f) ? period : 0.001f;
    if (pid->engine_ready != 0U)
    {
        xh::pid_engine::Construct(pid, pid->Kp, pid->Ki, pid->Kd, pid->max_out,
                                  pid->max_iout);
    }
    return XH_STATUS_OK;
}

extern "C" XH_Status XH_PID_v1_SetGains(XH_PID_v1_Controller *pid, float kp,
                                         float ki, float kd)
{
    (void)pid;
    (void)kp;
    (void)ki;
    (void)kd;
    return XH_STATUS_NOT_SUPPORT; /* static：参数固定 */
}

extern "C" XH_Status XH_PID_v1_SetLimits(XH_PID_v1_Controller *pid, float max_out,
                                         float max_iout)
{
    (void)pid;
    (void)max_out;
    (void)max_iout;
    return XH_STATUS_NOT_SUPPORT;
}

extern "C" void XH_PID_v1_SetIntegral(XH_PID_v1_Controller *pid, float iout)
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

extern "C" void XH_PID_v1_SetName(XH_PID_v1_Controller *pid, const char *name)
{
    (void)pid;
    (void)name;
}

extern "C" bool XH_PID_v1_IsDynamic(void)
{
    return false;
}
