#pragma once

#include "heater.hpp"
#include "tim.h"
#include <cstdint>

// PB1 / TIM3_CH4 高有效加热 PWM。CubeMX 已配置为 1 kHz、ARR=999、初始 CCR=0。
class TimPwmHeater final : public Heater {
public:
    TimPwmHeater(TIM_HandleTypeDef* tim, uint32_t channel) noexcept;
    TimPwmHeater(const TimPwmHeater&) = delete;
    TimPwmHeater& operator=(const TimPwmHeater&) = delete;

    [[nodiscard]] bool init(float max_duty_percent) noexcept override;
    [[nodiscard]] bool setDutyPercent(float duty_percent) noexcept override;
    void forceOff() noexcept override;
    [[nodiscard]] float dutyPercent() const noexcept override;
    [[nodiscard]] float maxDutyPercent() const noexcept { return max_duty_percent_; }
    [[nodiscard]] bool ready() const noexcept;

private:
    TIM_HandleTypeDef* const tim_;
    const uint32_t channel_;
    float max_duty_percent_{};
    float duty_percent_{};
    std::uint32_t period_counts_{};
    std::uint32_t max_compare_{};
    bool ready_{};
};
