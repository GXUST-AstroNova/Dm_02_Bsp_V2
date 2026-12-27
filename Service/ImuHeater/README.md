# IMU 恒温服务

`ImuHeaterService` 使用工程的位置式 PID，以 `ImuFeedback::temperature_c` 为反馈驱动一个 `Heater&`。它只负责控制与保护，不直接访问定时器；硬件实例由调用方构造并保证生命周期覆盖服务。

## 配置与控制

- 构造函数接收目标温度与最大占空比：目标为 °C（0–60，默认 40），上限为百分比（0–100，默认 80）。本地云台当前使用 50 °C、80%；参数非法时 `configValid()` 为假，初始化失败并保持输出关闭。
- PID 参数直接列在公开成员 `Pid_` 的初始化器里：`{0.7f, 0.1f, 0.0f, 100.0f, 0.05f, 100.0f}`，依次为 Kp、Ki、Kd、积分限幅、控制周期和输出限幅。`update()` 使用显式区间 `[0, max_duty_percent]` 调用 `CalculateBounded()`，因此实际输出不会超过构造上限。
- `init()` 清除锁存和控制历史并以 0% 启动输出，失败时关闭硬件；`update(feedback, now_ms)` 在主循环调用，按 50 ms 周期推进 PID；`disable()` 立即关闭输出并撤销闭环。
- `status()` 返回一致的 `Status` 快照，包含状态、温度、请求/实际占空比及锁存标志；`targetTemperatureC()`、`maxDutyPercent()`、`overTemperatureC()`、`configValid()` 分别提供只读配置查询。

## 保护

温度样本必须有效、距上次更新不超过 250 ms、有限且位于 −20–85 °C。无效或过期时立即输出 0% 并进入 `SensorFault`；连续有效 500 ms 后才重新闭环。温度超过“目标 + 5 °C”会锁存 `OverTemperature`，降温不会自动恢复。输出初始化或写入失败会锁存 `OutputFault`。超温与输出故障都须重新 `init()`（或重新上电）恢复。

最大占空比只是软件设定上限；实际值必须结合加热器、供电与 IMU 温升实测选择。软件保护不能替代硬件下拉、独立过温保护和可靠的应急断电。

## 用法

```cpp
#include "tim_pwm_heater.hpp"
#include "ImuHeaterService.hpp"

TimPwmHeater ImuHeaterPwm{&htim3, TIM_CHANNEL_4};
ImuHeaterService ImuHeater{ImuHeaterPwm, 50.0f, 80.0f};

void initHeater() {
    (void)ImuHeater.init();
}

void loopHeater(const Imu& imu) {
    ImuHeater.update(imu.feedback(), HAL_GetTick());
}
```

加热硬件、接线和紧急关断见 `Hardware/Heater/README.md`。
