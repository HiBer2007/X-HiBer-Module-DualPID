/**
  * @file       pid.h
  * @brief      PID 闭环控制库（C 接口）——基于 LibXR::PID 的可调扩展
  *
  * 同一套接口由两份实现提供，由构建预设选择：
  *   - Debug   : pid_dynamic.cpp 增益运行期可变并自动注册进 SWD 变量表
  *   - Release : pid_static.cpp  增益初始化后固定，set_gains 返回 0
  *
  * 计算内核统一采用 LibXR::PID（反馈微分 + dt 积分 + 抗积分饱和 + 周期角度），
  * 本库在它之上补齐 C 接口、按周期换算的旧增益映射与在线调参能力：
  *   p = Kp, i = Ki / period, d = Kd * period
  * 因此旧工程里的 Kp/Ki/Kd 数值含义保持不变。
  */
#ifndef PID_H
#define PID_H

#include "struct_typedef.h"

#ifdef __cplusplus
extern "C"
{
#endif

    enum PID_MODE
    {
        PID_POSITION = 0,
        PID_DELTA    = 1 /* LibXR 内核只实现位置式；该模式按位置式处理 */
    };

#define PID_ENGINE_STORAGE_SIZE 64

    typedef struct
    {
        uint8_t mode;
        /* PID 三参数（旧工程单位；内部换算后交给 LibXR::PID） */
        fp32 Kp;
        fp32 Ki;
        fp32 Kd;

        fp32 max_out;  /* 最大输出 */
        fp32 max_iout; /* 最大积分输出 */

        fp32 set;
        fp32 fdb;

        fp32 out;
        fp32 Pout;
        fp32 Iout;
        fp32 Dout;
        fp32 Dbuf[3];  /* 微分项 0最新 1上一次 2上上次 */
        fp32 error[3]; /* 误差项 0最新 1上一次 2上上次 */

        /* ---- 运行期调参 / SWD 注册 ---- */
        const char *name;  /* 注册名，NULL 时自动编号 */
        uint8_t swd_registered;
        uint8_t engine_ready;
        uint8_t reserved[2];

        /* ---- LibXR 引擎（由 PID_init 构造，禁止外部改写）---- */
        fp32 period;                                 /* 控制周期，单位 s */
        fp32 applied_kp, applied_ki, applied_kd;     /* 已下发给引擎的增益 */
        uint8_t engine[PID_ENGINE_STORAGE_SIZE] __attribute__((aligned(8)));
    } pid_type_def;

    void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout);

    fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set);

    void PID_clear(pid_type_def *pid);

    /**
      * @brief          设置控制周期（影响 i/d 换算与 LibXR 积分步长），单位 s
      *                 必须在 PID_init 之后、进入控制循环之前调用
      */
    void PID_set_period(pid_type_def *pid, fp32 period);

    /**
      * @brief          运行期修改增益（旧工程单位）
      * @retval         1 = 已应用；0 = 当前构建不支持（Release）
      */
    uint8_t PID_set_gains(pid_type_def *pid, fp32 kp, fp32 ki, fp32 kd);

    /**
      * @brief          运行期修改输出/积分限幅
      * @retval         1 = 已应用；0 = 当前构建不支持（Release）
      */
    uint8_t PID_set_limits(pid_type_def *pid, fp32 max_out, fp32 max_iout);

    /**
      * @brief          直接设置积分项输出（用于无扰启动、温控预置等）
      */
    void PID_set_integral(pid_type_def *pid, fp32 iout);

    void PID_set_name(pid_type_def *pid, const char *name);

    uint8_t PID_is_dynamic(void);

    /**
      * @brief          自检：与旧工程公式逐拍对比（恒定设定值）
      * @param[out]      max_err  最大输出偏差，可为空
      * @retval         0 = 通过，1 = 偏差过大
      */
    uint8_t PID_selftest(float *max_err);

#ifdef __cplusplus
}
#endif

#endif
