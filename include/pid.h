/**
  * @file       pid.h
  * @brief      PID 闭环控制库（C 接口）
  *
  * 同一套接口由两份实现提供，由构建预设选择：
  *   - Debug   : pid_dynamic.cpp  参数运行期可变，并自动注册到 SWD 变量表，
  *               上位机可在固件运行时直接改 Kp/Ki/Kd（AI 辅助调参）
  *   - Release : pid_static.cpp   参数初始化后固定，PID_set_gains() 直接返回 0，
  *               不产生 SWD 注册开销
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
        PID_DELTA
    };

    typedef struct
    {
        uint8_t mode;
        // PID 三参数
        fp32 Kp;
        fp32 Ki;
        fp32 Kd;

        fp32 max_out;  // 最大输出
        fp32 max_iout; // 最大积分输出

        fp32 set;
        fp32 fdb;

        fp32 out;
        fp32 Pout;
        fp32 Iout;
        fp32 Dout;
        fp32 Dbuf[3];  // 微分项 0最新 1上一次 2上上次
        fp32 error[3]; // 误差项 0最新 1上一次 2上上次

        /* ---- 运行期调参 / SWD 注册（Release 下仅占位，不参与控制）---- */
        const char *name;       /* 注册名，NULL 时使用自动编号 */
        uint8_t swd_registered; /* 内部使用 */
        uint8_t reserved[3];
    } pid_type_def;

    /**
      * @brief          pid 结构初始化
      * @param[out]     pid: PID 结构指针
      * @param[in]      mode: PID_POSITION / PID_DELTA
      * @param[in]      PID: {Kp, Ki, Kd}
      * @param[in]      max_out: 最大输出
      * @param[in]      max_iout: 最大积分输出
      */
    void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout);

    /**
      * @brief          pid 计算
      * @param[in,out]  pid: PID 结构指针
      * @param[in]      ref: 反馈值
      * @param[in]      set: 设定值
      * @retval         pid 输出
      */
    fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set);

    /**
      * @brief          清除积分与历史项
      */
    void PID_clear(pid_type_def *pid);

    /**
      * @brief          运行期修改增益（仅 Debug 实现生效）
      * @retval         1 = 已应用；0 = 当前构建不支持（Release）
      */
    uint8_t PID_set_gains(pid_type_def *pid, fp32 kp, fp32 ki, fp32 kd);

    /**
      * @brief          运行期修改输出/积分限幅（仅 Debug 实现生效）
      * @retval         1 = 已应用；0 = 当前构建不支持（Release）
      */
    uint8_t PID_set_limits(pid_type_def *pid, fp32 max_out, fp32 max_iout);

    /**
      * @brief          设置 SWD 注册名（需在 PID_init 之前调用；Release 下为空操作）
      */
    void PID_set_name(pid_type_def *pid, const char *name);

    /**
      * @brief          当前构建是否为动态调参版本
      */
    uint8_t PID_is_dynamic(void);

#ifdef __cplusplus
}
#endif

#endif
