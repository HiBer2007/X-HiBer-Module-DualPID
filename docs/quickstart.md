# X-HiBer-Module-DualPID 快速开始

## 1. 引入

```bash
git submodule add https://github.com/HiBer2007/X-HiBer-Module-DualPID.git submodules/X-HiBer-Module-DualPID
```

```cmake
# 依赖顺序：X-HiBer-OS 先于本库；LibXR 任选一种方式（见 README「依赖与集成」）
set(XH_PID_LIBXR_DIR "/path/to/libxr" CACHE PATH "" FORCE)
add_subdirectory(submodules/X-HiBer-OS)
add_subdirectory(submodules/X-HiBer-Module-DualPID)
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE xhiber_pid)   # 别名 XH::pid
```

可选缓存变量：`XH_PID_LIB_TYPE`（`STATIC`/`OBJECT`）、
`XH_PID_LIBXR_TARGET`（LibXR 目标名，默认 `xr`）、
`XH_PID_LIBXR_SCALAR`（默认 `float`）。

## 2. 选择实现

| 场景 | 配置 |
| --- | --- |
| 参数定型、追求最小开销 | 默认：`XH_PID_IMPL=static` |
| 需要运行期调参 / 上位机直写增益 | `-DXH_PID_IMPL=dynamic` |
| `dynamic` 且接了 X-HiBer-Driver-SWDVars | 默认 `XH_PID_WITH_SWD=ON`，增益整组注册进 SWD 变量表 |
| `dynamic` 但不需要 SWD 注册 | `-DXH_PID_WITH_SWD=OFF` |

`static` 下 `SetGains` / `SetLimits` 返回 `XH_STATUS_NOT_SUPPORT`，业务代码可
用同一套分支处理两种构建。

## 3. C++ 上手

```cpp
#include "xh_pid.hpp"

XH::PID::v1::Controller wheel;

void ControlInit(void)
{
  /* 增益沿用旧工程数值；周期非 1 ms 时给 period 参数（秒） */
  if (wheel.Init(2.0f, 0.004f, 0.02f, 50.0f, 20.0f, 0.002f) != XH_STATUS_OK) {
    /* 参数指针为空才会到这里 */
  }
  wheel.SetName("wheel");   /* dynamic + SWD：注册名，需在 Init 之前 */
}

float ControlStep(float target, float feedback)
{
  return wheel.Calc(target, feedback);
}

void TuneOnline(void)   /* 仅 dynamic 生效 */
{
  if (wheel.SetGains(2.2f, 0.004f, 0.02f) != XH_STATUS_OK) {
    /* static 构建：返回 XH_STATUS_NOT_SUPPORT，忽略即可 */
  }
}
```

## 4. C 兼容层上手

`XH_PID_v1_*` 是 `XH::PID::v1::Controller` 的 extern "C" 浅转接
（`src/xh_pid_c.cpp`），C ABI 签名稳定、行为与 C++ 权威层一致：

```c
#include "xh_pid.h"

static XH_PID_v1_Controller gimbal;

void GimbalInit(void)
{
  const float gains[3] = {2.0f, 0.004f, 0.02f};   /* Kp, Ki, Kd */
  (void)XH_PID_v1_Init(&gimbal, XH_PID_v1_MODE_POSITION, gains, 50.0f, 20.0f);
  (void)XH_PID_v1_SetPeriod(&gimbal, 0.002f);     /* 2 ms 循环必须设置 */
}

float GimbalStep(float set, float fdb)
{
  return XH_PID_v1_Calc(&gimbal, fdb, set);
}
```

无扰启动 / 温控预置：`XH_PID_v1_SetIntegral(&gimbal, 预置积分输出)`。

## 5. CCM 放置与调参通路

工程里有 X-HiBer-CCM（CMake 目标 `xhiber_ccm`）时，`XH_PID_v1_Alloc` 自动走
CCM 池——控制器实例与历史缓冲这类 CPU 独占的热数据放进零等待高速内存：

```c
XH_PID_v1_Controller *pid =
    (XH_PID_v1_Controller *)XH_PID_v1_Alloc(sizeof(XH_PID_v1_Controller));
/* ... 用完：XH_PID_v1_Free(pid); */
```

没有 `xhiber_ccm` 目标时同一接口退化为普通堆，代码不用改。
注意：DMA 缓冲严禁经此接口放入 CCM（DMA 到不了 CCM 地址域）。

`dynamic` + SWD：`Init` 前用 `XH_PID_v1_SetName` 起名（缺省自动编号 `pid_<n>`），
`Init` 后 `Kp/Ki/Kd` 整组出现在 SWD 变量表；上位机直写后下一拍
`XH_PID_v1_Calc` 即生效，无需调用 `SetGains`。

## 6. 自检

```c
float max_err = 0.0f;
XH_Status st = XH_PID_v1_Selftest(&max_err);
/* st == XH_STATUS_OK：与旧工程公式逐拍一致（偏差 < 1e-3） */
```

固件里可在调试任务中周期调用；PC 主机上把 `tests/selftest_main.cpp` 与
`src/xh_pid_c.cpp` + `src/` 任一实现 + `src/xh_pid_selftest.cpp` +
`src/xh_pid_common.cpp` 一起编译即可运行（需要 X-HiBer-OS 的 `xh_def.h`
与 LibXR 头文件的 `-I` 路径）。自检同时走 C++ 权威层与 C ABI 转接层，
两层结果必须一致。

## 7. 常见问题

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| CMake 报找不到 `xhiber_os` | 没先 `add_subdirectory(X-HiBer-OS)` | 按第 1 节调整顺序 |
| CMake 报需要 LibXR 头文件 | 既无 `xr` 目标也无 `XH_PID_LIBXR_DIR` | 给 LibXR `add_subdirectory`，或 `-DXH_PID_LIBXR_DIR=<libxr 根>` |
| `SetGains` 返回 `XH_STATUS_NOT_SUPPORT` | 当前是 `static` 实现 | 换 `-DXH_PID_IMPL=dynamic` |
| 设定值阶跃首拍输出偏小 | 引擎对反馈微分，设定值阶跃本就不产生微分踢动 | 属预期行为；需要更快响应请加 P 或用前馈 |
| 角度环走 ±π 最短路径需求 | 当前封装按线性误差（`cycle` 关闭） | 误差先自行折算到 ±π 再喂给控制器 |
| 换周期后积分行为像被清零 | `SetPeriod` 重建引擎状态 | 只在进入控制循环前调用 |
| `Alloc` 返回 NULL | size 为 0，或 CCM 池未初始化/耗尽 | 检查 `XH_CCM_v1_Init` 与池统计 |
