/**
  * @file       pid_static.cpp
  * @brief      PID 实现（Release 预设）：增益在初始化后固定，不提供运行期修改
  *
  * 与 pid_dynamic.cpp 提供完全相同的 C 接口；区别在于：
  *   - PID_set_gains()/PID_set_limits() 直接返回 0（参数固定）
  *   - 不做 SWD 注册，不引入调参相关的运行期开销
  */
#include "pid.h"
#include "pid_core.hpp"

extern "C" void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out,
                         fp32 max_iout)
{
    if ((pid == nullptr) || (PID == nullptr))
    {
        return;
    }

    pid->mode = mode;
    pid->Kp = PID[0];
    pid->Ki = PID[1];
    pid->Kd = PID[2];
    pid->max_out = max_out;
    pid->max_iout = max_iout;
    pid->swd_registered = 0U;
    br::pid_detail::ResetState(pid);
}

extern "C" fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set)
{
    return br::pid_detail::Calc(pid, ref, set);
}

extern "C" void PID_clear(pid_type_def *pid)
{
    if (pid != nullptr)
    {
        br::pid_detail::ResetState(pid);
    }
}

extern "C" uint8_t PID_set_gains(pid_type_def *pid, fp32 kp, fp32 ki, fp32 kd)
{
    /* Release 构建参数固定：明确拒绝运行期修改 */
    (void)pid;
    (void)kp;
    (void)ki;
    (void)kd;
    return 0U;
}

extern "C" uint8_t PID_set_limits(pid_type_def *pid, fp32 max_out, fp32 max_iout)
{
    (void)pid;
    (void)max_out;
    (void)max_iout;
    return 0U;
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
