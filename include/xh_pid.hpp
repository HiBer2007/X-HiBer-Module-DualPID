/**
  * @file       xh_pid.hpp
  * @brief      C++ 便捷封装（内部仍是 C 接口 + LibXR 引擎）
  */
#ifndef XH_PID_HPP
#define XH_PID_HPP

#include "pid.h"

namespace xh
{
class Pid
{
 public:
    void Init(float kp, float ki, float kd, float max_out, float max_iout,
              float period = 0.001f) noexcept
    {
        const float gains[3] = {kp, ki, kd};
        PID_init(&raw_, PID_POSITION, gains, max_out, max_iout);
        PID_set_period(&raw_, period);
    }

    /// @param set 目标值；@param fb 反馈值
    float Calc(float set, float fb) noexcept { return PID_calc(&raw_, fb, set); }

    void Reset() noexcept { PID_clear(&raw_); }

    bool SetGains(float kp, float ki, float kd) noexcept
    {
        return PID_set_gains(&raw_, kp, ki, kd) != 0U;
    }

    bool SetLimits(float max_out, float max_iout) noexcept
    {
        return PID_set_limits(&raw_, max_out, max_iout) != 0U;
    }

    void SetName(const char* name) noexcept { PID_set_name(&raw_, name); }

    void SetIntegral(float iout) noexcept { PID_set_integral(&raw_, iout); }

    pid_type_def& raw() noexcept { return raw_; }

 private:
    pid_type_def raw_{};
};
}  // namespace xh

#endif
