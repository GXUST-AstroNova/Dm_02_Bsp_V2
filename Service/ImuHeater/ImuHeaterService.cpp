#include "ImuHeaterService.hpp"

#include <algorithm>
#include <cmath>

namespace {
bool validTarget(float target) noexcept {
    return std::isfinite(target) &&
           target >= ImuHeaterService::kMinTargetTemperatureC &&
           target <= ImuHeaterService::kMaxTargetTemperatureC;
}

bool validDuty(float duty) noexcept {
    return std::isfinite(duty) && duty >= 0.0f && duty <= 100.0f;
}
} // namespace

ImuHeaterService::ImuHeaterService(Heater& heater, float target_temperature_c,
                                   float max_duty_percent) noexcept
    : heater_(heater),
      target_temperature_c_(target_temperature_c),
      max_duty_percent_(max_duty_percent),
      over_temperature_c_(target_temperature_c + kOverTemperatureMarginC),
      config_valid_(validTarget(target_temperature_c) && validDuty(max_duty_percent)) {
    Status_.state = config_valid_ ? State::Disabled : State::InvalidConfig;
    Status_.target_temperature_c = target_temperature_c_;
    Status_.max_duty_percent = max_duty_percent_;
    Status_.over_temperature_c = over_temperature_c_;
}

void ImuHeaterService::latchOutputFault() noexcept {
    heater_.forceOff();
    output_fault_latched_ = true;
    initialized_ = false;
    Pid_.Reset();
    Status_.requested_duty_percent = 0.0f;
    Status_.applied_duty_percent = 0.0f;
    Status_.initialized = false;
    Status_.output_fault_latched = true;
    Status_.state = State::OutputFault;
}

void ImuHeaterService::enterSensorFault() noexcept {
    recovery_required_ = true;
    have_valid_since_ = false;
    have_controlled_ = false;
    Pid_.Reset();
    setZeroDuty();
    if (!output_fault_latched_) {
        Status_.state = State::SensorFault;
    }
}

void ImuHeaterService::setZeroDuty() noexcept {
    Status_.requested_duty_percent = 0.0f;
    if (!initialized_ || output_fault_latched_) return;
    if (!heater_.setDutyPercent(0.0f)) {
        latchOutputFault();
        return;
    }
    Status_.applied_duty_percent = heater_.dutyPercent();
}

bool ImuHeaterService::init() noexcept {
    Pid_.Reset();
    initialized_ = false;
    over_temperature_latched_ = false;
    output_fault_latched_ = false;
    recovery_required_ = false;
    have_valid_since_ = false;
    have_controlled_ = false;
    valid_since_ms_ = 0U;
    last_control_ms_ = 0U;
    Status_ = {};
    Status_.target_temperature_c = target_temperature_c_;
    Status_.max_duty_percent = max_duty_percent_;
    Status_.over_temperature_c = over_temperature_c_;

    if (!config_valid_) {
        heater_.forceOff();
        Status_.state = State::InvalidConfig;
        return false;
    }
    if (!heater_.init(max_duty_percent_)) {
        heater_.forceOff();
        output_fault_latched_ = true;
        Status_.output_fault_latched = true;
        Status_.state = State::OutputFault;
        return false;
    }
    initialized_ = true;
    Status_.initialized = true;
    Status_.applied_duty_percent = heater_.dutyPercent();
    Status_.state = State::Disabled;
    return true;
}

void ImuHeaterService::disable() noexcept {
    initialized_ = false;
    Pid_.Reset();
    heater_.forceOff();
    Status_.requested_duty_percent = 0.0f;
    Status_.applied_duty_percent = 0.0f;
    Status_.initialized = false;
    Status_.state = State::Disabled;
}

void ImuHeaterService::update(const ImuFeedback& feedback, std::uint32_t now_ms) noexcept {
    if (!config_valid_) {
        heater_.forceOff();
        Status_.state = State::InvalidConfig;
        return;
    }
    if (!initialized_ || output_fault_latched_) return;
    if (over_temperature_latched_) {
        Status_.state = State::OverTemperature;
        return;
    }

    const std::uint32_t age_ms = now_ms - feedback.last_update_ms;
    Status_.sample_age_ms = age_ms;
    Status_.temperature_c = feedback.temperature_c;
    const bool sample_valid = feedback.valid && age_ms <= kSensorTimeoutMs &&
                              std::isfinite(feedback.temperature_c) &&
                              feedback.temperature_c >= kMinValidTemperatureC &&
                              feedback.temperature_c <= kMaxValidTemperatureC;
    Status_.sensor_valid = sample_valid;
    if (!sample_valid) {
        enterSensorFault();
        return;
    }

    if (feedback.temperature_c > over_temperature_c_) {
        over_temperature_latched_ = true;
        Status_.over_temperature_latched = true;
        Pid_.Reset();
        have_controlled_ = false;
        recovery_required_ = false;
        setZeroDuty();
        if (!output_fault_latched_) Status_.state = State::OverTemperature;
        return;
    }

    if (recovery_required_) {
        setZeroDuty();
        if (output_fault_latched_) return;
        if (!have_valid_since_) {
            have_valid_since_ = true;
            valid_since_ms_ = now_ms;
        }
        if (now_ms - valid_since_ms_ < kSensorRecoveryMs) {
            Status_.state = State::Recovering;
            return;
        }
        recovery_required_ = false;
        have_valid_since_ = false;
        have_controlled_ = false;
        Pid_.Reset();
    }

    if (have_controlled_ && now_ms - last_control_ms_ < kControlPeriodMs) return;
    last_control_ms_ = now_ms;
    have_controlled_ = true;

    float duty = Pid_.CalculateBounded(target_temperature_c_, feedback.temperature_c, 0.0f,
                                       0.0f, max_duty_percent_);
    if (!std::isfinite(duty)) {
        latchOutputFault();
        return;
    }
    duty = std::clamp(duty, 0.0f, max_duty_percent_);
    Status_.requested_duty_percent = duty;
    if (!heater_.setDutyPercent(duty)) {
        latchOutputFault();
        return;
    }
    Status_.applied_duty_percent = heater_.dutyPercent();
    Status_.state = State::Regulating;
}
