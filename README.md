# xr-dual-pid

同一套 C 接口的 PID 闭环控制库，按构建预设提供两份实现：

| 预设 | 实现 | 行为 |
|---|---|---|
| Debug | `src/pid_dynamic.cpp` | `PID_set_gains()` / `PID_set_limits()` 立即生效；`PID_init()` 把 `Kp/Ki/Kd` 自动注册进 SWD 变量表，可用 `xr-swd` 在线调参 |
| Release | `src/pid_static.cpp` | 参数在 `PID_init()` 后固定；`PID_set_gains()` 返回 0；不产生注册开销 |

接口（`include/pid.h`）：`PID_init` / `PID_calc` / `PID_clear` /
`PID_set_gains` / `PID_set_limits` / `PID_set_name` / `PID_is_dynamic`。

```cmake
add_subdirectory(third_party/xr-dual-pid)
target_link_libraries(app PRIVATE xr_dual_pid)
```

`PID_set_name(&pid, "bal.rate")` 需在 `PID_init()` 之前调用，作为 SWD 里的可读名字。