/* SPDX-License-Identifier: LGPL-3.0-or-later */
/**
 * @file    xh_pid.h
 * @brief   X-HiBer-Module-DualPID —— 双实现 PID 闭环控制库（C 兼容转接层）。
 *
 * 分层（家族标准）：权威实现在 xh_pid.hpp 的 XH::PID::v1::Controller
 * （C++）；本文件只声明 C ABI——XH_PID_v1_* 全部是它的 extern "C" 浅转接
 * （src/xh_pid_c.cpp），签名与存储结构对调用方零感知。
 *
 * 定位：**软件模块库**。计算内核是 LibXR::PID（声明式引擎依赖，引入方式见
 * README「依赖与集成」）：反馈微分（无设定值踢动）、按 dt 积分、积分限幅 +
 * 抗饱和退饱和、输出限幅；内核另具备周期角度误差（CycleValue）能力，当前
 * 封装按线性误差使用（cycle 关闭）。
 *
 * 同一套接口由两份实现提供，构建时用 XH_PID_IMPL 选择：
 *   - dynamic : 增益运行期可变，可自动注册进 SWD 变量表供上位机调参；
 *   - static  : 增益初始化后固定，SetGains/SetLimits 返回
 *               XH_STATUS_NOT_SUPPORT，不产生注册开销。
 *
 * 旧工程增益换算（保持逐周期数值含义不变）：
 *   p = Kp, i = Ki / period, d = Kd * period
 * 因此旧工程里调好的 Kp/Ki/Kd 数值可直接沿用。
 */
#ifndef XH_PID_H
#define XH_PID_H

#include "xh_def.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 版本字符串。 */
const char *XH_PID_v1_Version(void);

/* ------------------------------------------------------------------------- */
/* 类型                                                                       */
/* ------------------------------------------------------------------------- */

/**
 * @brief 控制模式。
 * @note  引擎内核为位置式；DELTA 模式当前按位置式处理。
 */
typedef enum XH_PID_v1_Mode : int32_t {
  XH_PID_v1_MODE_POSITION = 0, /**< 位置式 */
  XH_PID_v1_MODE_DELTA = 1     /**< 按位置式处理 */
} XH_PID_v1_Mode;

/** @brief 引擎（LibXR::PID<float>）存储区字节数。 */
#define XH_PID_v1_STORAGE_BYTES 64u
/** @brief 引擎存储区对齐要求。 */
#define XH_PID_v1_STORAGE_ALIGN 8u

/**
 * @brief PID 控制器（开放结构：可静态分配，观测字段可直接读取）。
 *
 * 观测字段（每拍 Calc 后更新，兼容旧工程调试习惯）：
 *   error[3] 误差项（0 最新）、Dbuf[3] 微分项（0 最新）、
 *   Pout / Iout / Dout / out 三项分量与总输出、set / fdb 最近设定与反馈。
 *
 * Kp/Ki/Kd 为连续 float[3]（供 SWD 变量表整组注册），禁止外部改写 engine
 * 存储区与 engine_ready 标志。
 */
typedef struct XH_PID_v1_Controller {
  int32_t mode; /* XH_PID_v1_Mode */
  /* PID 三参数（旧工程单位；内部换算后交给 LibXR::PID） */
  float Kp;
  float Ki;
  float Kd;

  float max_out;  /* 最大输出 */
  float max_iout; /* 最大积分输出 */

  float set;
  float fdb;

  float out;
  float Pout;
  float Iout;
  float Dout;
  float Dbuf[3];  /* 微分项 0最新 1上一次 2上上次 */
  float error[3]; /* 误差项 0最新 1上一次 2上上次 */

  /* ---- 运行期调参 / SWD 注册 ---- */
  const char *name; /* 注册名，NULL 时自动编号（dynamic） */
  uint8_t swd_registered;
  uint8_t engine_ready;
  uint8_t reserved[2];

  /* ---- 引擎（由 XH_PID_v1_Init 构造，禁止外部改写）---- */
  float period;                             /* 控制周期，单位 s */
  float applied_kp, applied_ki, applied_kd; /* 已下发给引擎的增益 */
  uint8_t engine[XH_PID_v1_STORAGE_BYTES] XH_ALIGNAS(XH_PID_v1_STORAGE_ALIGN);
} XH_PID_v1_Controller;

/* ------------------------------------------------------------------------- */
/* 控制接口                                                                   */
/* ------------------------------------------------------------------------- */

/**
 * @brief          初始化控制器（构造引擎并复位观测字段）。
 * @param pid      控制器；由调用方分配（静态或 XH_PID_v1_Alloc）。
 * @param mode     XH_PID_v1_Mode。
 * @param gains    增益 {Kp, Ki, Kd}，旧工程单位。
 * @param max_out  输出限幅。
 * @param max_iout 积分项输出限幅。
 * @retval         XH_STATUS_OK / XH_STATUS_PTR_NULL。
 */
XH_Status XH_PID_v1_Init(XH_PID_v1_Controller *pid, XH_PID_v1_Mode mode,
                         const float gains[3], float max_out, float max_iout);

/**
 * @brief  一拍计算。内部按当前 Kp/Ki/Kd/period 换算后调用 LibXR::PID。
 *         pid 为空或未初始化时返回 0。
 */
float XH_PID_v1_Calc(XH_PID_v1_Controller *pid, float ref, float set);

/** @brief 清零引擎与全部观测字段。 */
void XH_PID_v1_Clear(XH_PID_v1_Controller *pid);

/**
 * @brief  设置控制周期（影响 i/d 换算与引擎积分步长），单位 s。
 *         必须在 Init 之后、进入控制循环之前调用；默认 1 ms。
 * @retval XH_STATUS_OK / XH_STATUS_PTR_NULL。
 */
XH_Status XH_PID_v1_SetPeriod(XH_PID_v1_Controller *pid, float period);

/**
 * @brief  运行期修改增益（旧工程单位）。
 * @retval XH_STATUS_OK 已应用（dynamic）；
 *         XH_STATUS_NOT_SUPPORT 当前构建不支持（static）；
 *         XH_STATUS_PTR_NULL 参数为空。
 */
XH_Status XH_PID_v1_SetGains(XH_PID_v1_Controller *pid, float kp, float ki,
                             float kd);

/**
 * @brief  运行期修改输出/积分限幅。
 * @retval 同 XH_PID_v1_SetGains。
 */
XH_Status XH_PID_v1_SetLimits(XH_PID_v1_Controller *pid, float max_out,
                              float max_iout);

/**
 * @brief 直接设置积分项输出（用于无扰启动、温控预置等）。
 *        I 增益过小（≈0）时为空操作。
 */
void XH_PID_v1_SetIntegral(XH_PID_v1_Controller *pid, float iout);

/**
 * @brief 设置注册名（需在 Init 之前调用；仅 dynamic + SWD 注册使用）。
 */
void XH_PID_v1_SetName(XH_PID_v1_Controller *pid, const char *name);

/** @brief 当前构建是否为 dynamic 实现（增益运行期可变）。 */
bool XH_PID_v1_IsDynamic(void);

/* ------------------------------------------------------------------------- */
/* 自检与内存                                                                 */
/* ------------------------------------------------------------------------- */

/**
 * @brief      自检：与旧工程公式逐拍对比（恒定设定值、正弦反馈）。
 * @param[out] max_err 最大输出偏差，可为空。
 * @retval     XH_STATUS_OK 通过（偏差 < 1e-3）；
 *             XH_STATUS_CHECK_ERR 偏差过大。
 */
XH_Status XH_PID_v1_Selftest(float *max_err);

/**
 * @brief 分配控制器 / 历史缓冲内存。
 *        构建时能取到 X-HiBer-CCM（CMake 目标 xhiber_ccm）则走 CCM 池
 *        （XH_CCM_v1_Alloc，零等待高速内存），否则退化为普通堆（malloc）。
 *        size 为 0 或内存不足时返回 NULL。
 */
void *XH_PID_v1_Alloc(uint32_t size);

/** @brief 释放 XH_PID_v1_Alloc 的内存；ptr 为 NULL 时为空操作。 */
void XH_PID_v1_Free(void *ptr);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XH_PID_H */
