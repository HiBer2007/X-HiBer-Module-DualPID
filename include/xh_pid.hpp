/* SPDX-License-Identifier: LGPL-3.0-or-later */
/**
 * @file    xh_pid.hpp
 * @brief   X-HiBer-Module-DualPID 的 C++ 推荐接口（内部仍是 C 接口 + LibXR 引擎）。
 */
#ifndef XH_PID_HPP
#define XH_PID_HPP

#include "xh_pid.h"

namespace XH
{
namespace PID
{
/** @brief 当前默认 API 版本；将来加 v2 时把 inline 从 v1 换成 v2 即可切换默认版本。 */
inline namespace v1
{
/**
 * @brief PID 控制器（C 函数 XH_PID_v1_* 的浅封装）。
 *
 * 用法：Init 一次 → 控制循环里逐拍 Calc(set, fb)；换目标/复位用 Reset。
 * 增益单位与旧工程一致（Kp/Ki/Kd 按 period 换算交给 LibXR::PID）。
 */
class Controller
{
 public:
  /**
   * @brief 初始化控制器并设置控制周期。
   * @param kp/ki/kd 增益（旧工程单位）
   * @param max_out  输出限幅
   * @param max_iout 积分项输出限幅
   * @param period   控制周期（秒），默认 1 ms
   */
  XH_Status Init(float kp, float ki, float kd, float max_out, float max_iout,
                 float period = 0.001f) noexcept
  {
    const float gains[3] = {kp, ki, kd};
    const XH_Status st =
        XH_PID_v1_Init(&raw_, XH_PID_v1_MODE_POSITION, gains, max_out, max_iout);
    if (st != XH_STATUS_OK)
    {
      return st;
    }
    return XH_PID_v1_SetPeriod(&raw_, period);
  }

  /// @param set 目标值；@param fb 反馈值
  float Calc(float set, float fb) noexcept
  {
    return XH_PID_v1_Calc(&raw_, fb, set);
  }

  void Reset() noexcept { XH_PID_v1_Clear(&raw_); }

  /// @retval true 已应用（dynamic）；false 当前构建不支持（static）
  bool SetGains(float kp, float ki, float kd) noexcept
  {
    return XH_PID_v1_SetGains(&raw_, kp, ki, kd) == XH_STATUS_OK;
  }

  /// @retval 同 SetGains
  bool SetLimits(float max_out, float max_iout) noexcept
  {
    return XH_PID_v1_SetLimits(&raw_, max_out, max_iout) == XH_STATUS_OK;
  }

  void SetName(const char *name) noexcept { XH_PID_v1_SetName(&raw_, name); }

  void SetIntegral(float iout) noexcept { XH_PID_v1_SetIntegral(&raw_, iout); }

  /// 底层 C 结构（观测字段 / SWD 注册直接可用）。
  XH_PID_v1_Controller &raw() noexcept { return raw_; }

 private:
  XH_PID_v1_Controller raw_{};
};
}  // namespace v1
}  // namespace PID
}  // namespace XH

#endif
