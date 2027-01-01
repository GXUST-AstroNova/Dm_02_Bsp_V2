#include "tim_pwm_heater.hpp"
#include "imu_heater_safe_state.h"

#include <cmath>

namespace {

// 上电复位/非云台角色不启动 PWM，PB1 保持复位状态；由硬件下拉确保外部驱动关断。
volatile bool emergency_latched = false;

// 先断开定时器通道，再把 PB1 作为普通推挽输出强制拉低。只写寄存器，供异常上下文调用。
void forceHeaterPinLow() noexcept {
    // Error_Handler 可能在外设初始化早期进入；GPIOB 时钟未开时先打开，确保能主动拉低。
    if ((RCC->AHB4ENR & RCC_AHB4ENR_GPIOBEN) == 0U) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
    }
    GPIOB->BSRR = GPIO_BSRR_BR1;
    GPIOB->OTYPER &= ~GPIO_OTYPER_OT1;
    GPIOB->PUPDR &= ~GPIO_PUPDR_PUPD1_Msk;
    GPIOB->MODER = (GPIOB->MODER & ~GPIO_MODER_MODER1_Msk) |
                   (1UL << GPIO_MODER_MODER1_Pos); // 01: 通用推挽输出，ODR 已为 0
}

void forcePwmHardwareOff() noexcept {
    // TIM3 时钟未开时它无法驱动输出，不需要也不应访问未使能外设的寄存器。
    if ((RCC->APB1LENR & RCC_APB1LENR_TIM3EN) != 0U) {
        TIM3->CCER &= ~TIM_CCER_CC4E;
        TIM3->CCR4 = 0U;
    }
    forceHeaterPinLow();
}

} // namespace

extern "C" void ImuHeater_EmergencyOff(void) {
    emergency_latched = true;
    forcePwmHardwareOff();
}

TimPwmHeater::TimPwmHeater(TIM_HandleTypeDef* tim, uint32_t channel) noexcept
    : tim_(tim), channel_(channel) {}

bool TimPwmHeater::ready() const noexcept {
    return ready_ && !emergency_latched;
}

float TimPwmHeater::dutyPercent() const noexcept {
    return ready() ? duty_percent_ : 0.0f;
}

void TimPwmHeater::forceOff() noexcept {
    ready_ = false;
    duty_percent_ = 0.0f;
    if (tim_ != nullptr && tim_->Instance == TIM3) {
        forcePwmHardwareOff();
    }
}

bool TimPwmHeater::init(float max_duty_percent) noexcept {
    if (tim_ == nullptr || tim_->Instance != TIM3 || channel_ != TIM_CHANNEL_4 ||
        !std::isfinite(max_duty_percent) || max_duty_percent < 0.0f ||
        max_duty_percent > 100.0f) {
        forceOff();
        return false;
    }

    const std::uint32_t period = static_cast<std::uint32_t>(tim_->Init.Period) + 1U;
    if (period == 0U) {
        forceOff();
        return false;
    }
    const auto max_compare = static_cast<std::uint32_t>(
        std::floor((static_cast<double>(max_duty_percent) * period) / 100.0));

    forceOff();
    // 直接寄存器紧急关断不会更新 HAL 的通道状态；显式初始化时同步回 READY。
    (void)HAL_TIM_PWM_Stop(tim_, channel_);
    emergency_latched = false;
    // EmergencyOff 或 forceOff 会把 PB1 切为普通输出；启动 PWM 前恢复为 AF2/TIM3。
    GPIO_InitTypeDef Gpio{};
    Gpio.Pin = GPIO_PIN_1;
    Gpio.Mode = GPIO_MODE_AF_PP;
    Gpio.Pull = GPIO_NOPULL;
    Gpio.Speed = GPIO_SPEED_FREQ_LOW;
    Gpio.Alternate = GPIO_AF2_TIM3;
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_Init(GPIOB, &Gpio);
    period_counts_ = period;
    max_duty_percent_ = max_duty_percent;
    max_compare_ = max_compare;
    __HAL_TIM_SET_COMPARE(tim_, channel_, 0U);
    if (HAL_TIM_PWM_Start(tim_, channel_) != HAL_OK) {
        ImuHeater_EmergencyOff();
        return false;
    }
    duty_percent_ = 0.0f;
    ready_ = true;
    return true;
}

bool TimPwmHeater::setDutyPercent(float duty_percent) noexcept {
    if (!ready() || !std::isfinite(duty_percent) || duty_percent < 0.0f ||
        duty_percent > 100.0f) {
        forceOff();
        return false;
    }
    const float bounded = duty_percent > max_duty_percent_ ? max_duty_percent_ : duty_percent;
    auto compare = static_cast<std::uint32_t>(
        std::floor((static_cast<double>(bounded) * period_counts_) / 100.0));
    if (compare > max_compare_) compare = max_compare_;
    if (compare > period_counts_) compare = period_counts_;
    __HAL_TIM_SET_COMPARE(tim_, channel_, compare);
    duty_percent_ = static_cast<float>(compare) * 100.0f / static_cast<float>(period_counts_);
    return true;
}
