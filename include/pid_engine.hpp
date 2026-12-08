/* SPDX-License-Identifier: LGPL-3.0-or-later */
/**
 * @file       pid_engine.hpp
 * @brief      LibXR::PID 的 C 结构适配层（dynamic/static 共用）。
 *
 * 引擎用法与数值语义保持原状：Param{k=1, p=Kp, i=Ki/period, d=Kd*period,
 * i_limit=max_iout, out_limit=max_out, cycle=false}，逐拍 Calculate(set, ref,
 * period) 并同步旧工程观测量（error[] / Dbuf[] / Pout / Iout / Dout）。
 */
#ifndef PID_ENGINE_HPP
#define PID_ENGINE_HPP

#include <new>

#include "xh_pid.h"
#include "pid.hpp" /* LibXR */

namespace xh::pid_engine
{
static_assert(sizeof(LibXR::PID<float>) <= XH_PID_v1_STORAGE_BYTES,
              "XH_PID_v1_STORAGE_BYTES too small for LibXR::PID<float>");

inline LibXR::PID<float>* Get(XH_PID_v1_Controller* pid)
{
    return std::launder(reinterpret_cast<LibXR::PID<float>*>(pid->engine));
}

inline void ResetMirror(XH_PID_v1_Controller* pid)
{
    pid->set = pid->fdb = 0.0f;
    pid->out = pid->Pout = pid->Iout = pid->Dout = 0.0f;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->error[0] = pid->error[1] = pid->error[2] = 0.0f;
}

/// 用当前 Kp/Ki/Kd/period 重新构造（或重设）LibXR 引擎
inline void Construct(XH_PID_v1_Controller* pid, float kp, float ki, float kd,
                      float max_out, float max_iout)
{
    const float period = (pid->period > 0.0f) ? pid->period : 0.001f;
    pid->period = period;
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->max_out = max_out;
    pid->max_iout = max_iout;

    LibXR::PID<float>::Param param{};
    param.k = 1.0f;
    param.p = kp;
    param.i = ki / period;
    param.d = kd * period;
    param.i_limit = max_iout;
    param.out_limit = max_out;
    param.cycle = false;

    new (pid->engine) LibXR::PID<float>(param);
    pid->applied_kp = kp;
    pid->applied_ki = ki;
    pid->applied_kd = kd;
    pid->engine_ready = 1U;
    ResetMirror(pid);
}

/// 增益被外部（上位机/调参代码）改动后重新下发
inline void ApplyGains(XH_PID_v1_Controller* pid)
{
    if (pid->engine_ready == 0U)
    {
        return;
    }
    LibXR::PID<float>* engine = Get(pid);
    engine->SetP(pid->Kp);
    engine->SetI(pid->Ki / pid->period);
    engine->SetD(pid->Kd * pid->period);
    pid->applied_kp = pid->Kp;
    pid->applied_ki = pid->Ki;
    pid->applied_kd = pid->Kd;
}

inline void ApplyLimits(XH_PID_v1_Controller* pid)
{
    if (pid->engine_ready == 0U)
    {
        return;
    }
    LibXR::PID<float>* engine = Get(pid);
    engine->SetOutLimit(pid->max_out);
    engine->SetILimit(pid->max_iout);
}

inline float Calc(XH_PID_v1_Controller* pid, float ref, float set)
{
    if ((pid == nullptr) || (pid->engine_ready == 0U))
    {
        return 0.0f;
    }

    LibXR::PID<float>* engine = Get(pid);
    engine->SetOutLimit(pid->max_out);
    engine->SetILimit(pid->max_iout);

    const float out = engine->Calculate(set, ref, pid->period);

    /* 兼容旧工程的观测量 */
    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->error[0] = engine->LastError();
    pid->Dbuf[2] = pid->Dbuf[1];
    pid->Dbuf[1] = pid->Dbuf[0];
    pid->Dbuf[0] = pid->error[0] - pid->error[1];

    pid->set = set;
    pid->fdb = ref;
    pid->Pout = engine->P() * engine->LastError();
    pid->Iout = engine->I() * engine->GetIntegralError();
    pid->Dout = -engine->LastDerivative();
    pid->out = out;
    return out;
}
}  // namespace xh::pid_engine

#endif
