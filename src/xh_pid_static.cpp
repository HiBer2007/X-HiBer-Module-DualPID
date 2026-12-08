/* SPDX-License-Identifier: LGPL-3.0-or-later */
/**
 * @file       xh_pid_static.cpp
 * @brief      XH::PID::v1::Controller 实现（static 预设）：基于 LibXR::PID，
 *             增益初始化后固定。
 */
#include "pid_engine.hpp"
#include "xh_pid.hpp"

namespace XH
{
namespace PID
{
inline namespace v1
{

XH_Status Controller::Init(XH_PID_v1_Mode mode, const float gains[3], float max_out,
                          float max_iout) noexcept
{
    if (gains == nullptr)
    {
        return XH_STATUS_PTR_NULL;
    }

    raw_.mode = static_cast<int32_t>(mode);
    raw_.period = 0.001f;
    raw_.swd_registered = 0U;
    xh::pid_engine::Construct(&raw_, gains[0], gains[1], gains[2], max_out, max_iout);
    return XH_STATUS_OK;
}

float Controller::Calc(float set, float fb) noexcept
{
    return xh::pid_engine::Calc(&raw_, fb, set);
}

void Controller::Clear() noexcept
{
    if (raw_.engine_ready != 0U)
    {
        xh::pid_engine::Get(&raw_)->Reset();
        xh::pid_engine::ResetMirror(&raw_);
    }
}

XH_Status Controller::SetPeriod(float period_s) noexcept
{
    raw_.period = (period_s > 0.0f) ? period_s : 0.001f;
    if (raw_.engine_ready != 0U)
    {
        xh::pid_engine::Construct(&raw_, raw_.Kp, raw_.Ki, raw_.Kd, raw_.max_out,
                                  raw_.max_iout);
    }
    return XH_STATUS_OK;
}

XH_Status Controller::SetGains(float kp, float ki, float kd) noexcept
{
    (void)kp;
    (void)ki;
    (void)kd;
    return XH_STATUS_NOT_SUPPORT; /* static：参数固定 */
}

XH_Status Controller::SetLimits(float max_out, float max_iout) noexcept
{
    (void)max_out;
    (void)max_iout;
    return XH_STATUS_NOT_SUPPORT;
}

void Controller::SetIntegral(float iout) noexcept
{
    if (raw_.engine_ready == 0U)
    {
        return;
    }

    LibXR::PID<float> *engine = xh::pid_engine::Get(&raw_);
    const float i_gain = engine->I();
    if (i_gain > 1.0e-6f)
    {
        engine->SetIntegralError(iout / i_gain);
        raw_.Iout = iout;
    }
}

void Controller::SetName(const char *name) noexcept
{
    (void)name;
}

bool Controller::IsDynamic() noexcept
{
    return false;
}

}  // namespace v1
}  // namespace PID
}  // namespace XH
