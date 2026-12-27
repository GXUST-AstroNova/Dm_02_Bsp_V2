# PWM 加热器

## 文件

| 文件 | 内容 |
| --- | --- |
| `heater.hpp` | `Heater` 抽象输出接口，只描述初始化、占空比和立即关断，不依赖定时器寄存器。 |
| `tim_pwm_heater.hpp/.cpp` | `TimPwmHeater`：PB1 / TIM3_CH4 高有效 PWM 的寄存器实现。 |
| `imu_heater_safe_state.h` | C ABI 的 `ImuHeater_EmergencyOff()`，供 C 异常路径调用。 |

`TimPwmHeater` 是固定板级实现，只接受已初始化的 `TIM3` 与 `TIM_CHANNEL_4`。CubeMX 将该通道配置为 1 kHz、ARR=999、初始 CCR=0；外部驱动须由硬件下拉保证复位和软件未启动时关断。

## 接口语义

- `init(max_duty_percent)`：上限取 0–100 的有限百分比；校验定时器、通道和参数后，以 0% 占空比启动 PWM。参数、定时器或 HAL 启动失败时返回 `false`，输出保持关闭。
- `setDutyPercent(duty_percent)`：仅在已就绪时接受 0–100 的有限请求，超过初始化上限时钳至上限制；写入后 `dutyPercent()` 返回按定时器计数周期实际量化的占空比。请求非法或写输出失败时立即关断，重新调用 `init()` 才能恢复。
- `forceOff()`：立即撤销软件就绪状态，并断开 TIM3 通道、把 PB1 拉低；之后必须重新 `init()`。
- `ready()`、`maxDutyPercent()`、`dutyPercent()`：分别报告当前是否可输出、初始化上限和实际占空比。未就绪时占空比读数为 0。

## 异常关断

`ImuHeater_EmergencyOff()` 可在异常上下文调用：它置紧急锁存，关闭 TIM3_CH4 的比较输出并把 PB1 切为普通推挽低电平，不等待 HAL、不使用动态内存。调用方应在 `Error_Handler`、NMI 和各类 Fault 进入死循环前调用它，且不要在正常控制中断中调用。

紧急锁存只能由后续成功执行的 `init()` 清除。正常中断、调试断点或 CPU 停机不会触发该函数；热态调试前应人工断开加热电源，硬件还应具备独立过温保护。

## 用法

```cpp
#include "tim_pwm_heater.hpp"

TimPwmHeater ImuHeaterPwm{&htim3, TIM_CHANNEL_4};

bool startHeater() {
    return ImuHeaterPwm.init(80.0f);
}
```

恒温闭环、温度有效性检查和故障锁存见 `Service/ImuHeater` 的文档。
