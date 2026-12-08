/* SPDX-License-Identifier: LGPL-3.0-or-later */
/**
 * @file    xh_pid_c.cpp
 * @brief   C ABI 转接层：XH_PID_v1_* 全部为 XH::PID::v1 权威实现的
 *          extern "C" 浅转接（一行式转调，无独立逻辑）。
 *
 * Controller 与 XH_PID_v1_Controller 布局逐字节兼容（xh_pid.hpp 有
 * static_assert），C ABI 句柄指针零拷贝转译为权威对象，调用方零感知。
 * 空指针检查在转接层完成，权威层不再判空 this。
 */
#include "xh_pid.hpp"

namespace
{
/* C ABI 句柄 -> 权威对象（布局兼容由 static_assert 保证） */
inline XH::PID::v1::Controller *AsController(XH_PID_v1_Controller *pid) noexcept
{
    return reinterpret_cast<XH::PID::v1::Controller *>(pid);
}
}  // namespace

const char *XH_PID_v1_Version(void)
{
    return XH::PID::v1::Version();
}

XH_Status XH_PID_v1_Init(XH_PID_v1_Controller *pid, XH_PID_v1_Mode mode,
                         const float gains[3], float max_out, float max_iout)
{
    if ((pid == nullptr) || (gains == nullptr))
    {
        return XH_STATUS_PTR_NULL;
    }
    return AsController(pid)->Init(mode, gains, max_out, max_iout);
}

float XH_PID_v1_Calc(XH_PID_v1_Controller *pid, float ref, float set)
{
    if (pid == nullptr)
    {
        return 0.0f;
    }
    return AsController(pid)->Calc(set, ref);
}

void XH_PID_v1_Clear(XH_PID_v1_Controller *pid)
{
    if (pid == nullptr)
    {
        return;
    }
    AsController(pid)->Clear();
}

XH_Status XH_PID_v1_SetPeriod(XH_PID_v1_Controller *pid, float period)
{
    if (pid == nullptr)
    {
        return XH_STATUS_PTR_NULL;
    }
    return AsController(pid)->SetPeriod(period);
}

XH_Status XH_PID_v1_SetGains(XH_PID_v1_Controller *pid, float kp, float ki, float kd)
{
    if (pid == nullptr)
    {
        return XH_STATUS_PTR_NULL;
    }
    return AsController(pid)->SetGains(kp, ki, kd);
}

XH_Status XH_PID_v1_SetLimits(XH_PID_v1_Controller *pid, float max_out, float max_iout)
{
    if (pid == nullptr)
    {
        return XH_STATUS_PTR_NULL;
    }
    return AsController(pid)->SetLimits(max_out, max_iout);
}

void XH_PID_v1_SetIntegral(XH_PID_v1_Controller *pid, float iout)
{
    if (pid == nullptr)
    {
        return;
    }
    AsController(pid)->SetIntegral(iout);
}

void XH_PID_v1_SetName(XH_PID_v1_Controller *pid, const char *name)
{
    if (pid == nullptr)
    {
        return;
    }
    AsController(pid)->SetName(name);
}

bool XH_PID_v1_IsDynamic(void)
{
    return XH::PID::v1::Controller::IsDynamic();
}

XH_Status XH_PID_v1_Selftest(float *max_err)
{
    return XH::PID::v1::Controller::Selftest(max_err);
}

void *XH_PID_v1_Alloc(uint32_t size)
{
    return XH::PID::v1::Alloc(size);
}

void XH_PID_v1_Free(void *ptr)
{
    XH::PID::v1::Free(ptr);
}
