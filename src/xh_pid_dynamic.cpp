/* SPDX-License-Identifier: LGPL-3.0-or-later */
/**
 * @file       xh_pid_dynamic.cpp
 * @brief      PID 实现（dynamic 预设）：基于 LibXR::PID，增益运行期可变并注册到 SWD。
 */
#include <cstdio>

#include "pid_engine.hpp"
#include "xh_pid.h"

#if defined(XH_PID_WITH_SWD)
#include "xh_swd.h"

namespace
{
uint16_t g_pid_auto_index = 0U;
}
#endif

extern "C" XH_Status XH_PID_v1_Init(XH_PID_v1_Controller *pid, XH_PID_v1_Mode mode,
                                    const float PID[3], float max_out, float max_iout)
{
    if ((pid == nullptr) || (PID == nullptr))
    {
        return XH_STATUS_PTR_NULL;
    }

    pid->mode = static_cast<int32_t>(mode);
    pid->period = 0.001f; /* 默认 1 ms，2 ms 循环请调用 XH_PID_v1_SetPeriod */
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
    pid->swd_registered = (xh_swd_register_f32(reg_name, &pid->Kp, 3, 1) == 0) ? 1U : 0U;
#else
    (void)pid->name;
#endif
    return XH_STATUS_OK;
}

extern "C" float XH_PID_v1_Calc(XH_PID_v1_Controller *pid, float ref, float set)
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

extern "C" XH_Status XH_PID_v1_SetGains(XH_PID_v1_Controller *pid, float kp, float ki,
                                        float kd)
{
    if (pid == nullptr)
    {
        return XH_STATUS_PTR_NULL;
    }

    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    xh::pid_engine::ApplyGains(pid);
    return XH_STATUS_OK;
}

extern "C" XH_Status XH_PID_v1_SetLimits(XH_PID_v1_Controller *pid, float max_out,
                                         float max_iout)
{
    if (pid == nullptr)
    {
        return XH_STATUS_PTR_NULL;
    }

    pid->max_out = max_out;
    pid->max_iout = max_iout;
    xh::pid_engine::ApplyLimits(pid);
    return XH_STATUS_OK;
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
    if (pid != nullptr)
    {
        pid->name = name;
    }
}

extern "C" bool XH_PID_v1_IsDynamic(void)
{
    return true;
}
