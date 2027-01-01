#pragma once

#include "heater.hpp"
#include "imu.hpp"
#include "pid.hpp"

#include <cstdint>
#include <limits>

// IMU 恒温服务：使用工程现有的位置式 PID，以 BMI088 温度为反馈驱动加热 PWM。
// 目标温度在构造时以 °C 给出，最大占空比在构造时以百分比 0..100 给出。
class ImuHeaterService final {
public:
    static constexpr float kDefaultTargetTemperatureC = 40.0f;
    static constexpr float kDefaultMaxDutyPercent = 80.0f;
    static constexpr float kMinTargetTemperatureC = 0.0f;
    static constexpr float kMaxTargetTemperatureC = 60.0f;
    static constexpr float kMinValidTemperatureC = -20.0f;
    static constexpr float kMaxValidTemperatureC = 85.0f;
    static constexpr float kOverTemperatureMarginC = 5.0f;
    static constexpr std::uint32_t kSensorTimeoutMs = 250U;
    static constexpr std::uint32_t kSensorRecoveryMs = 500U;
    static constexpr std::uint32_t kControlPeriodMs = 50U;

    enum class State : std::uint8_t {
        Disabled,
        Regulating,
        SensorFault,
        Recovering,
        OverTemperature,
        OutputFault,
        InvalidConfig,
    };

    struct Status {
        State state{State::Disabled};
        float temperature_c{std::numeric_limits<float>::quiet_NaN()};
        float requested_duty_percent{};
        float applied_duty_percent{};
        float target_temperature_c{};
        float max_duty_percent{};
        float over_temperature_c{};
        std::uint32_t sample_age_ms{};
        bool initialized{};
        bool sensor_valid{};
        bool over_temperature_latched{};
        bool output_fault_latched{};
    };

    ImuHeaterService(Heater& heater,
                     float target_temperature_c = kDefaultTargetTemperatureC,
                     float max_duty_percent = kDefaultMaxDutyPercent) noexcept;
    ImuHeaterService(const ImuHeaterService&) = delete;
    ImuHeaterService& operator=(const ImuHeaterService&) = delete;

    // 校验构造参数并启动输出（初始占空比 0）。参数非法或硬件启动失败返回 false 并保持关闭。
    [[nodiscard]] bool init() noexcept;
    // 主循环周期调用。耗时仅由固定控制周期决定，不使用阻塞延时。
    void update(const ImuFeedback& feedback, std::uint32_t now_ms) noexcept;
    // 显式关闭并撤销闭环；重新启动须调用 init()。
    void disable() noexcept;
    [[nodiscard]] Status status() const noexcept { return Status_; }
    [[nodiscard]] float targetTemperatureC() const noexcept { return target_temperature_c_; }
    [[nodiscard]] float maxDutyPercent() const noexcept { return max_duty_percent_; }
    [[nodiscard]] float overTemperatureC() const noexcept { return over_temperature_c_; }
    [[nodiscard]] bool configValid() const noexcept { return config_valid_; }

    // 位置式 PID：Kp=0.7 %/°C，Ki=0.1 %/(°C·s)，Kd=0，积分限幅=100 °C·s，
    // 控制周期=0.05 s，输出限幅=100%。update() 再将输出限制到 [0, max_duty_percent_]。
    PositionalPID Pid_{0.7f, 0.1f, 0.0f, 100.0f, 0.05f, 100.0f};

private:
    void latchOutputFault() noexcept;
    void enterSensorFault() noexcept;
    void setZeroDuty() noexcept;

    Heater& heater_;
    const float target_temperature_c_;
    const float max_duty_percent_;
    const float over_temperature_c_;
    const bool config_valid_;
    bool initialized_{};
    bool over_temperature_latched_{};
    bool output_fault_latched_{};
    bool recovery_required_{};
    bool have_valid_since_{};
    bool have_controlled_{};
    std::uint32_t valid_since_ms_{};
    std::uint32_t last_control_ms_{};
    Status Status_{};
};
