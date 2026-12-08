/* SPDX-License-Identifier: LGPL-3.0-or-later */
/**
 * @file    xh_pid.hpp
 * @brief   X-HiBer-Module-DualPID 的 C++ 权威接口。
 *
 * 分层（家族标准）：本文件承载完整实现——XH::PID::v1::Controller 的
 * Init/Calc/Clear/SetPeriod/SetGains/SetLimits/SetIntegral/SetName/IsDynamic/
 * Selftest，以及内存与版本服务（Alloc/Free/Version）。xh_pid.h 的
 * XH_PID_v1_* 只是 extern "C" 浅转接（src/xh_pid_c.cpp），C 调用方零感知。
 *
 * Controller 与 XH_PID_v1_Controller 布局兼容（文件尾 static_assert）：
 * 唯一数据成员就是该 C 结构，C ABI 句柄指针零拷贝转译为本对象。
 *
 * 双实现：XH_PID_IMPL 决定 Controller 方法由哪份定义编译——
 *   dynamic   增益运行期可变，可注册进 SWD 变量表；
 *   static    增益初始化后固定，SetGains/SetLimits 返回
 *             XH_STATUS_NOT_SUPPORT。
 *
 * 计算内核是 LibXR::PID（声明式引擎依赖）：反馈微分（无设定值踢动）、
 * 按 dt 积分、积分限幅 + 抗饱和退饱和、输出限幅；引擎适配见 pid_engine.hpp。
 * 旧工程增益换算：p = Kp, i = Ki / period, d = Kd * period，
 * 旧工程里调好的 Kp/Ki/Kd 数值含义不变。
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
/** @brief 版本字符串。 */
const char *Version();

/**
 * @brief 分配控制器 / 历史缓冲内存。
 *        构建时能取到 X-HiBer-CCM（CMake 目标 xhiber_ccm）则走 CCM 池
 *        （XH_CCM_v1_Alloc，零等待高速内存），否则退化为普通堆（malloc）。
 *        size 为 0 或内存不足时返回 nullptr。
 */
void *Alloc(uint32_t size);

/** @brief 释放 Alloc 的内存；ptr 为 nullptr 时为空操作。 */
void Free(void *ptr);

/**
 * @brief PID 控制器（权威实现；XH_PID_v1_* C ABI 是它的浅转接）。
 *
 * 用法：构造后 Init 一次 → 控制循环里逐拍 Calc(set, fb)；复位用 Clear。
 * 增益单位与旧工程一致（Kp/Ki/Kd 按 period 换算交给 LibXR::PID）。
 * 观测字段经 raw() 直读（error[3] / Dbuf[3] / Pout / Iout / Dout / out）。
 */
class Controller
{
 public:
  Controller() noexcept : raw_{} {}

  /**
   * @brief 完整初始化：构造引擎并复位观测字段；控制周期默认 1 ms。
   * @param mode     XH_PID_v1_Mode。
   * @param gains    增益 {Kp, Ki, Kd}，旧工程单位。
   * @param max_out  输出限幅。
   * @param max_iout 积分项输出限幅。
   * @retval         XH_STATUS_OK / XH_STATUS_PTR_NULL（gains 为空）。
   */
  XH_Status Init(XH_PID_v1_Mode mode, const float gains[3], float max_out,
                 float max_iout) noexcept;

  /**
   * @brief 便捷初始化：位置式 + 指定控制周期（秒）。
   *        等价于完整 Init 后跟一次 SetPeriod。
   */
  XH_Status Init(float kp, float ki, float kd, float max_out, float max_iout,
                 float period_s = 0.001f) noexcept
  {
    const float gains[3] = {kp, ki, kd};
    const XH_Status st =
        Init(XH_PID_v1_MODE_POSITION, gains, max_out, max_iout);
    if (st != XH_STATUS_OK)
    {
      return st;
    }
    return SetPeriod(period_s);
  }

  /// 一拍计算。@param set 目标值；@param fb 反馈值。未 Init 时返回 0。
  float Calc(float set, float fb) noexcept;

  /// 清零引擎与全部观测字段。
  void Clear() noexcept;

  /**
   * @brief 设置控制周期（影响 i/d 换算与引擎积分步长），单位 s。
   *        会重建引擎状态（积分清零），只应在进入控制循环前调用。
   */
  XH_Status SetPeriod(float period_s) noexcept;

  /**
   * @brief 运行期修改增益（旧工程单位）。
   * @retval XH_STATUS_OK 已应用（dynamic）；
   *         XH_STATUS_NOT_SUPPORT 当前构建不支持（static）。
   */
  XH_Status SetGains(float kp, float ki, float kd) noexcept;

  /// 运行期修改输出/积分限幅。@retval 同 SetGains。
  XH_Status SetLimits(float max_out, float max_iout) noexcept;

  /// 直接设置积分项输出（无扰启动、温控预置等）。I 增益过小（≈0）时空操作。
  void SetIntegral(float iout) noexcept;

  /// 设置 SWD 注册名（dynamic + SWD 注册；需在 Init 之前）。
  void SetName(const char *name) noexcept;

  /// 当前构建是否为 dynamic 实现（增益运行期可变）。
  static bool IsDynamic() noexcept;

  /**
   * @brief 自检：与旧工程公式逐拍对比（恒定设定值、正弦反馈）。
   * @param[out] max_err 最大输出偏差，可为空。
   * @retval     XH_STATUS_OK 通过（偏差 < 1e-3）；
   *             XH_STATUS_CHECK_ERR 偏差过大。
   */
  static XH_Status Selftest(float *max_err) noexcept;

  /// 底层 C ABI 存储结构（观测字段 / SWD 注册直接可用）。
  XH_PID_v1_Controller &raw() noexcept { return raw_; }

 private:
  XH_PID_v1_Controller raw_;
};

/* C ABI 浅转接的前提：布局逐字节兼容，句柄指针零拷贝转译。 */
static_assert(sizeof(Controller) == sizeof(XH_PID_v1_Controller),
              "Controller must be layout-compatible with XH_PID_v1_Controller");
static_assert(alignof(Controller) == alignof(XH_PID_v1_Controller),
              "Controller must be layout-compatible with XH_PID_v1_Controller");

}  // namespace v1
}  // namespace PID
}  // namespace XH

#endif
