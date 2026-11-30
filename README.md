# xh-dual-pid

同一套 C 接口的 PID 闭环控制库，**计算内核是 LibXR::PID**，按构建预设提供两份实现：

| 预设 | 实现 | 行为 |
|---|---|---|
| Debug | `src/pid_dynamic.cpp` | 增益运行期可变（`PID_set_gains` / 直接写 SWD 变量），并自动注册进 SWD 表供上位机调参 |
| Release | `src/pid_static.cpp` | 增益初始化后固定，`PID_set_gains()` 返回 0，不产生注册开销 |

## 与 LibXR::PID 的关系

LibXR 的 `PID` 提供：反馈微分（无设定值踢动）、按 `dt` 积分、输出/积分限幅、
抗积分饱和（饱和时只允许“退饱和方向”的积分更新）、周期角度误差（`cycle`）。
本库在其之上补齐：

- C 结构 `pid_type_def` + C 接口，便于嵌入现有 C 工程；
- **按旧的逐周期增益换算**：`p = Kp`、`i = Ki / period`、`d = Kd * period`，
  这样旧工程里调好的 `Kp/Ki/Kd` 数值含义不变；
- 控制周期显式化（`PID_set_period`，默认 1 ms）；
- 运行期调参 + SWD 注册（Debug）与固定参数（Release）；
- 兼容旧观测字段：`error[] / Dbuf[] / Pout / Iout / Dout / out`。

### 实测对比（同一一阶对象，dt=1ms，映射后的旧增益）

| 项目 | 旧公式 | 本库（LibXR 内核） |
|---|---|---|
| 阶跃响应（峰值/终值） | 0.8796 / 0.8796 | 0.8796 / 0.8796（完全一致） |
| 设定值阶跃首拍输出（微分踢动） | 2.50 | **2.00**（无踢动） |
| 周期角度误差（-π+0.1 ↔ π-0.1） | -6.083 | **0.200** |
| 饱和后反向退饱和 | 1.000（保持饱和） | **0.000（立即退出）** |

`src/pid_selftest.cpp` 在恒定设定值、正弦反馈下逐拍对比新旧实现，
`tests/selftest_main.cpp` 可在 PC 上直接跑（需要 LibXR 头文件）：

```powershell
g++ -std=c++20 -O2 -DLIBXR_DEFAULT_SCALAR=float -DLIBXR_SINGLE_CORE=1 `
    -I include -I <balance_robot>/modules/common/include `
    -I <libxr>/src/core -I <libxr>/src/utils `
    tests/selftest_main.cpp src/pid_static.cpp src/pid_selftest.cpp -o selftest
./selftest   # -> PASS, max |ours - legacy| ~ 5e-7
```

## 接口

```c
void    PID_init(pid_type_def *, uint8_t mode, const fp32 gains[3], fp32 max_out, fp32 max_iout);
void    PID_set_period(pid_type_def *, fp32 period_s);   /* 2ms 循环必须调用 */
void    PID_set_name(pid_type_def *, const char *name);  /* 需在 PID_init 之前 */
fp32    PID_calc(pid_type_def *, fp32 ref, fp32 set);
void    PID_clear(pid_type_def *);
uint8_t PID_set_gains(pid_type_def *, fp32 kp, fp32 ki, fp32 kd);   /* Debug: 1 / Release: 0 */
uint8_t PID_set_limits(pid_type_def *, fp32 max_out, fp32 max_iout);
void    PID_set_integral(pid_type_def *, fp32 iout);     /* 无扰启动 / 温控预置 */
uint8_t PID_is_dynamic(void);
uint8_t PID_selftest(float *max_err);
```

C++ 便捷封装见 `include/xh_pid.hpp`。

## 接入

```cmake
add_subdirectory(third_party/xh-dual-pid)
target_link_libraries(app PRIVATE xh_dual_pid)   # 需要 LibXR 头文件（target xr）
```

Debug 构建默认要求 `xh_swd_vars` 目标存在（增益注册），不需要时传
`-DXH_PID_WITH_SWD=OFF`。
