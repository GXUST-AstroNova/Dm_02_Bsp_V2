#pragma once

#include <cstdint>

#include "sbus.h"

namespace gimbal
{

// 遥控服务层对上层提供的单帧状态（SI 单位）。
struct RcState
{
    bool online = false;
    bool failsafe = false;
    bool enable = false;
    float pitch_rate = 0.0f;  // rad/s，俯仰轴角速度指令
    float yaw_rate = 0.0f;    // rad/s，航向轴遥控量（供后续 Yaw 轴使用）
};

// 遥控服务：持有 SBUS 接收机，负责链路恢复与通道到轴指令的映射。
class transmission
{
public:
    struct Config
    {
        uint8_t pitch_ch = 1;      // 0 基通道号
        uint8_t yaw_ch = 0;        // yaw 轴通道（0 基，供后续 Yaw 轴使用）
        uint8_t enable_ch = 4;
        float deadband = 0.04f;
        float enable_threshold = 0.5f;
        bool enable_high = true;
        uint32_t timeout_ms = 100;
        uint32_t recover_ms = 100;
        float max_rate = 1.0f;     // pitch 轴最大角速度 rad/s
        float max_yaw_rate = 1.0f; // yaw 轴最大角速度 rad/s
    };

    explicit transmission(UART_HandleTypeDef* uart);
    transmission(UART_HandleTypeDef* uart, const Config& cfg);

    bool Init() { return sbus_.Init() == 0; }
    void Loop();
    RcState Read() const;

private:
    Config cfg_;
    Sbus sbus_;
    uint32_t recover_tick_ = 0;
};

}  // namespace gimbal
