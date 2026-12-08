/* SPDX-License-Identifier: LGPL-3.0-or-later */
/**
 * @file       xh_pid_dynamic.cpp
 * @brief      XH::PID::v1::Controller 实现（dynamic 预设）：基于 LibXR::PID，
 *             增益运行期可变并注册到 SWD。
 */
#include "pid_engine.hpp"
#include "xh_pid.hpp"

#if defined(XH_PID_WITH_SWD)
#include <cstdio>

#include "xh_swd.h"

namespace
{
uint16_t g_pid_auto_index = 0U;
}
#endif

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
    raw_.period = 0.001f; /* 默认 1 ms，2 ms 循环请调用 SetPeriod */
    raw_.swd_registered = 0U;
    xh::pid_engine::Construct(&raw_, gains[0], gains[1], gains[2], max_out, max_iout);

#if defined(XH_PID_WITH_SWD)
    /* 把 Kp/Ki/Kd（旧工程单位）作为一条可写记录注册给上位机 */
    char auto_name[XH_SWD_NAME_LEN];
    const char *reg_name = raw_.name;
    if ((reg_name == nullptr) || (reg_name[0] == '\0'))
    {
        std::snprintf(auto_name, sizeof(auto_name), "pid_%u",
                     static_cast<unsigned int>(++g_pid_auto_index));
        reg_name = auto_name;
    }
    raw_.swd_registered = (xh_swd_register_f32(reg_name, &raw_.Kp, 3, 1) == 0) ? 1U : 0U;
#endif
    return XH_STATUS_OK;
}

float Controller::Calc(float set, float fb) noexcept
{
    /* 上位机直接改 Kp/Ki/Kd 后，本周期立即生效 */
    if ((raw_.Kp != raw_.applied_kp) || (raw_.Ki != raw_.applied_ki) ||
        (raw_.Kd != raw_.applied_kd))
    {
        xh::pid_engine::ApplyGains(&raw_);
    }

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
    raw_.Kp = kp;
    raw_.Ki = ki;
    raw_.Kd = kd;
    xh::pid_engine::ApplyGains(&raw_);
    return XH_STATUS_OK;
}

XH_Status Controller::SetLimits(float max_out, float max_iout) noexcept
{
    raw_.max_out = max_out;
    raw_.max_iout = max_iout;
    xh::pid_engine::ApplyLimits(&raw_);
    return XH_STATUS_OK;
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
    raw_.name = name;
}

bool Controller::IsDynamic() noexcept
{
    return true;
}

}  // namespace v1
}  // namespace PID
}  // namespace XH
