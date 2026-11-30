/**
  * @file       pid_dynamic.cpp
  * @brief      PID 实现（Debug 预设）：增益运行期可变，并自动注册到 SWD 变量表
  *
  * 与 pid_static.cpp 提供完全相同的 C 接口；区别只在本文件的
  * PID_set_gains()/PID_set_limits() 会立即生效，且 PID_init() 会把
  * {Kp,Ki,Kd} 注册进 SWD 表（可写），供上位机在线调参。
  */
#include <cstdio>

#include "pid.h"
#include "pid_core.hpp"
#include "xr_swd.h"

namespace
{
/// 未显式命名的 PID 使用自动编号，保证注册表内名字唯一
uint16_t g_pid_auto_index = 0U;
}  // namespace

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
    br::pid_detail::ResetState(pid);

    /* 把增益注册给上位机（Kp/Ki/Kd 在结构体内连续存放） */
    char auto_name[XR_SWD_NAME_LEN];
    const char *reg_name = pid->name;
    if ((reg_name == nullptr) || (reg_name[0] == '\0'))
    {
        std::snprintf(auto_name, sizeof(auto_name), "pid_%u",
                      static_cast<unsigned int>(++g_pid_auto_index));
        reg_name = auto_name;
    }

    pid->swd_registered =
        (xr_swd_register_f32(reg_name, &pid->Kp, 3, 1) == 0) ? 1U : 0U;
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
    if (pid == nullptr)
    {
        return 0U;
    }

    /* 逐个写入：上位机（SWD 写内存）与固件写同一组变量时不会看到半更新组合 */
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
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
    return 1U;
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
