# X-HiBer-Module-DualPID

双实现 PID 闭环控制**模块库**。分层为家族标准：**C++ 权威实现**
（`xh_pid.hpp`，`XH::PID::v1::Controller`）+ **extern "C" 浅转接**
（`xh_pid.h`，`XH_PID_v1_*`，C ABI 稳定、调用方零感知）。计算内核是
[LibXR](https://github.com/xrobot-robotics/LibXR) 的 `LibXR::PID`（声明式引擎
依赖，见「依赖与集成」）：反馈微分、按 `dt` 积分、积分限幅 + 抗饱和退饱和、
输出限幅。权威实现提供两份编译定义，构建时二选一：

| 实现（`XH_PID_IMPL`） | 权威实现源文件 | 行为 |
| --- | --- | --- |
| `static`（默认） | `src/xh_pid_static.cpp` | 增益初始化后固定；`SetGains` / `SetLimits` 返回 `XH_STATUS_NOT_SUPPORT`，零注册开销 |
| `dynamic` | `src/xh_pid_dynamic.cpp` | 增益运行期可变（接口调用或上位机直写变量）；可选自动注册进 SWD 变量表 |

两份定义编译出**同一组 `XH::PID::v1::Controller` 方法符号**，链接期二选一；
`src/xh_pid_c.cpp` 里的 `XH_PID_v1_*` extern "C" 转接层两案共用，与
`XH_PID_v1_Controller` 存储结构逐字节兼容（`xh_pid.hpp` 有 static_assert）。

## 特性

- **内核为 LibXR::PID**：反馈微分（设定值阶跃无微分踢动）、按控制周期 `dt` 积分、
  积分限幅 + 抗饱和（饱和时只允许退饱和方向的积分更新，反向立即退出）、输出限幅；
  内核另具备周期角度误差（`CycleValue`）能力，当前封装按线性误差使用。
- **旧工程增益直用**：内部换算 `p = Kp`、`i = Ki / period`、`d = Kd * period`，
  旧工程里逐周期调好的 `Kp/Ki/Kd` 数值含义不变。
- **控制周期显式化**：默认 1 ms，`SetPeriod` 一行切换（2 ms 循环必须设置）。
- **观测字段兼容**：`error[3]` / `Dbuf[3]` / `Pout` / `Iout` / `Dout` / `out` 每拍更新，
  旧调试习惯不变。
- **双实现零代码差异**：业务代码同一套，链接期决定增益是否可变。
- **调参通路**（`dynamic`）：`SetGains` 运行期改参；接 X-HiBer-Driver-SWDVars 时
  `Kp/Ki/Kd` 整组注册进 SWD 变量表，上位机直写、下一拍生效。
- **可选 CCM 内存**：工程里有 X-HiBer-CCM 时，`XH_PID_v1_Alloc/Free` 走 CCM
  高速内存池（零等待、O(1)），把控制器实例 / 历史缓冲放进去；无 CCM 时退化为普通堆。
- **自检内建**：`XH_PID_v1_Selftest` 在恒定设定值、正弦反馈下与旧工程公式逐拍对比，
  固件与 PC 主机均可运行。

## 依赖与集成

| 依赖 | 性质 | 用途 |
| --- | --- | --- |
| X-HiBer-OS | 必须 | 公开错误码 `XH_Status`（`xh_def.h`） |
| LibXR | 必须（引擎） | `LibXR::PID` 计算内核（仅头文件参与编译，无链接产物） |
| X-HiBer-CCM | 可选 | `XH_PID_v1_Alloc/Free` 走 CCM 池（无则退化普通堆） |
| X-HiBer-Driver-SWDVars | 可选 | `dynamic` + `XH_PID_WITH_SWD=ON` 时的增益注册表 |

LibXR 是引擎声明式依赖，两种引入方式任选其一：

```cmake
# 方式 a：宿主工程先加 LibXR（CMake 目标默认名 xr），本库自动链接
set(LIBXR_SYSTEM "freertos")
add_subdirectory(third_party/libxr libxr)
add_subdirectory(submodules/X-HiBer-OS)
add_subdirectory(submodules/X-HiBer-Module-DualPID)
target_link_libraries(app PRIVATE xhiber_pid)

# 方式 b：不整仓引入 LibXR，只给源码根（本库自建 INTERFACE 目标提供
#         pid.hpp 的包含路径与 LIBXR_DEFAULT_SCALAR 宏）
set(XH_PID_LIBXR_DIR "/path/to/libxr" CACHE PATH "" FORCE)
add_subdirectory(submodules/X-HiBer-OS)
add_subdirectory(submodules/X-HiBer-Module-DualPID)
target_link_libraries(app PRIVATE xhiber_pid)
```

两种方式必须提供其一：既没有 `xr` 目标也没有 `XH_PID_LIBXR_DIR` 时，CMake 直接
报出包含两种解法的配置错误。

### CMake 缓存变量

| 变量 | 类型 | 默认 | 说明 |
| --- | --- | --- | --- |
| `XH_PID_LIB_TYPE` | STRING | `STATIC` | 库类型：`STATIC` 或 `OBJECT` |
| `XH_PID_IMPL` | STRING | `static` | 实现：`static`（增益固定）或 `dynamic`（增益运行期可变） |
| `XH_PID_WITH_SWD` | BOOL | `ON` | `dynamic` 实现是否把增益注册到 SWD 变量表 |
| `XH_PID_LIBXR_TARGET` | STRING | `xr` | LibXR 的 CMake 目标名（方式 a） |
| `XH_PID_LIBXR_DIR` | PATH | 空 | LibXR 源码根目录（方式 b） |
| `XH_PID_LIBXR_SCALAR` | STRING | `float` | LibXR 默认标量类型（仅方式 b 使用） |

非法取值使 CMake 直接 `FATAL_ERROR`。编译标准 C23 / C++17；因 LibXR 引擎头
（`libxr_def.hpp` 使用 `<concepts>`），本库 C++ 源文件经依赖目标自动抬升到 C++20，
与 X-HiBer-OS 的 libxr 后端同一处理方式。

## 快速上手

C++ 权威接口（`xh_pid.hpp`，`XH::PID::v1::Controller`）：

```cpp
#include "xh_pid.hpp"

XH::PID::v1::Controller wheel;   /* 静态分配，亦可 XH_PID_v1_Alloc 放入 CCM */

void ControlInit(void)
{
  /* Kp/Ki/Kd 用旧工程数值；周期非 1 ms 时给第 6 个参数 */
  wheel.Init(2.0f, 0.004f, 0.02f, /*max_out=*/50.0f, /*max_iout=*/20.0f,
             /*period_s=*/0.002f);
}

float ControlStep(float target, float feedback)   /* 每控制周期调用一次 */
{
  return wheel.Calc(target, feedback);
}
```

C 兼容层（`xh_pid.h`，`XH_PID_v1_*` 为 `XH::PID::v1::Controller` 的
extern "C" 浅转接，签名与上表权威方法一一对应）：

```c
#include "xh_pid.h"

static XH_PID_v1_Controller gimbal;   /* 开放结构，直接静态分配 */

void GimbalInit(void)
{
  const float gains[3] = {2.0f, 0.004f, 0.02f};   /* Kp, Ki, Kd */
  (void)XH_PID_v1_Init(&gimbal, XH_PID_v1_MODE_POSITION,
                       gains, 50.0f, 20.0f);
  (void)XH_PID_v1_SetPeriod(&gimbal, 0.002f);     /* 2 ms 循环 */
}

float GimbalStep(float set, float fdb)
{
  float out = XH_PID_v1_Calc(&gimbal, fdb, set);
  /* 观测字段：gimbal.error[0] / gimbal.Pout / gimbal.Iout / gimbal.Dout ... */
  return out;
}
```

更多走查（`dynamic` 调参、SWD 注册、CCM 放置、自检）见
[docs/quickstart.md](docs/quickstart.md)。

## 接口参考

C ABI（`xh_pid.h`；全部为 `XH::PID::v1::Controller` 同名方法的 extern "C"
浅转接，实现见 `src/xh_pid_c.cpp`）：
```c
const char *XH_PID_v1_Version(void);
XH_Status   XH_PID_v1_Init(XH_PID_v1_Controller *, XH_PID_v1_Mode,
                           const float gains[3], float max_out, float max_iout);
float       XH_PID_v1_Calc(XH_PID_v1_Controller *, float ref, float set);
void        XH_PID_v1_Clear(XH_PID_v1_Controller *);
XH_Status   XH_PID_v1_SetPeriod(XH_PID_v1_Controller *, float period_s);   /* Init 后、循环前 */
XH_Status   XH_PID_v1_SetGains(XH_PID_v1_Controller *, float kp, float ki, float kd);
XH_Status   XH_PID_v1_SetLimits(XH_PID_v1_Controller *, float max_out, float max_iout);
void        XH_PID_v1_SetIntegral(XH_PID_v1_Controller *, float iout);    /* 无扰启动/预置 */
void        XH_PID_v1_SetName(XH_PID_v1_Controller *, const char *name);  /* 需在 Init 前 */
bool        XH_PID_v1_IsDynamic(void);
XH_Status   XH_PID_v1_Selftest(float *max_err);
void       *XH_PID_v1_Alloc(uint32_t size);   /* CCM 池或普通堆 */
void        XH_PID_v1_Free(void *ptr);
```

`SetGains` / `SetLimits`：`dynamic` 实现返回 `XH_STATUS_OK`；`static` 实现返回
`XH_STATUS_NOT_SUPPORT`。空指针一律 `XH_STATUS_PTR_NULL`。

### `XH_PID_v1_Controller` 主要字段

| 字段 | 说明 |
| --- | --- |
| `Kp` / `Ki` / `Kd` | 增益（旧工程单位），连续 `float[3]`，`dynamic` 下可被上位机直写、下一拍生效 |
| `period` | 控制周期（秒），参与 i/d 换算与引擎积分步长 |
| `max_out` / `max_iout` | 输出限幅 / 积分项输出限幅 |
| `set` / `fdb` / `out` | 最近设定、反馈、总输出 |
| `Pout` / `Iout` / `Dout` | 三项分量（每拍更新） |
| `error[3]` / `Dbuf[3]` | 误差/微分历史（0 最新，兼容旧工程布局） |
| `name` / `swd_registered` | SWD 注册名与注册状态（仅 `dynamic`） |
| `engine[64]` | LibXR::PID 引擎存储区，`Init` 构造，禁止外部改写 |

## 行为与约束

- **增益换算**：引擎收到的是 `p = Kp`、`i = Ki / period`、`d = Kd * period`。
  改变 `period` 会重建引擎状态（积分清零），因此 `SetPeriod` 只应在进入控制循环前调用。
- **微分形式**：对**反馈**微分（`d * k * d(fb)/dt`），设定值阶跃不产生微分踢动；
  `Dout` 观测值为 `-d * d(fb)/dt`。首个有效拍从零微分起步。
- **积分限幅与抗饱和**：积分状态先钳位到 `i_limit = max_iout`；输出会饱和时
  只接受**能减小饱和幅度**的积分更新（未饱和→将饱和：拒绝；已饱和：只允许退饱和
  方向），因此反向后立即退出饱和。`i = 0` 或 `i_limit = 0` 时积分项整体禁用。
- **周期角度**：引擎具备 `CycleValue` 周期误差能力（如 ±π 角度环）；当前封装固定按
  线性误差（`cycle = false`）使用。角度环需要走 ±π 最短路径时，不要直接把原始连续
  计数喂给本封装。
- **模式**：引擎为位置式；`XH_PID_v1_MODE_DELTA` 当前按位置式处理。
- **调用上下文**：`Calc` 无动态分配、无重入状态，任务或 ISR 均可调用；但**同一
  控制器实例必须在同一上下文串行调用**（一个实例一个循环线程），多实例之间天然并发安全。
- **非法输入**：`sp` / `fb` / `dt` 非有限值或 `dt ≤ 0` 时引擎保持上一拍输出不变。
- **自检判据**：`XH_PID_v1_Selftest` 2000 拍、恒定设定值 + 正弦反馈，
  与旧工程逐周期公式对比，最大偏差 < 1e-3 判 `XH_STATUS_OK`，否则
  `XH_STATUS_CHECK_ERR`；`max_err` 出参可空。
- **CCM 内存**：`XH_PID_v1_Alloc/Free` 仅用于控制器实例与历史缓冲这类
  **CPU 独占数据**；DMA 缓冲严禁经此接口放入 CCM。

## 文档

| 文档 | 内容 |
| --- | --- |
| [docs/quickstart.md](docs/quickstart.md) | 引入 → 选实现 → C++/C 上手 → 调参与 CCM 放置 → 常见问题 |

## 性能与资源开销

独立编译（同工具链同 `-Os` 档）：static 实现全套（C 转接层 + common + static 实现 + 自检）FLASH 2078 B / SRAM 160 B；dynamic 实现文件对照为 FLASH 1584 B。每个控制器实例为一个小结构（连续增益 float[3] + 观测字段 + 64 B 引擎区，实际大小以 `sizeof(XH_PID_v1_Controller)` 为准）。

## 版本

`0.1.0`（`XH::PID::v1::Version()` / `XH_PID_v1_Version()` / CMake
`PROJECT_VERSION`）。

## 许可

本项目采用 **OH IT'S HiBer'S SHIT 私有许可证（OIHS）版本 1.1**。OIHS 是私有、源码可用的许可证，不是开源许可证，不向公众授予使用许可。

除 OIHS 1.1 明确允许的情形外，任何使用均须取得单独的书面 OIHS-UAL；商业使用须取得明确允许商业使用的 UAL。官方发布的二进制发行文件可无需 UAL 用于非商业用途。贡献受 OIHS-CLA 管辖（参见 https://github.com/HiBer2007/OIHS）。

- 英文正式文本：[LICENSE](LICENSE)
- 中文译本：[LICENSE.CN](LICENSE.CN)

SPDX-License-Identifier: LicenseRef-OIHS-1.1
