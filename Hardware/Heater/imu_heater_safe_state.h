#pragma once

#ifdef __cplusplus
extern "C" {
#endif

// 可从 C 异常处理程序和 Error_Handler 调用的最小安全关断函数。
// 只操作 TIM3_CH4/PB1 和紧急锁存，不依赖 C++ 运行时、动态内存或阻塞 HAL。
void ImuHeater_EmergencyOff(void);

#ifdef __cplusplus
}
#endif
