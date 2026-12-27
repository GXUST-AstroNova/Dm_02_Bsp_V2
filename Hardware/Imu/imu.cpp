#include "imu.hpp"
#include "irq_guard.hpp"

ImuFeedback Imu::feedback() const noexcept {
    IrqGuard Guard;
    return Feedback_;
}

bool Imu::online(std::uint32_t timeout_ms) const noexcept {
    IrqGuard Guard;
    return Feedback_.valid && HAL_GetTick() - Feedback_.last_update_ms <= timeout_ms;
}

void Imu::publish(ImuFeedback Sample) noexcept {
    IrqGuard Guard;
    Sample.last_update_ms = HAL_GetTick();
    Sample.sequence = Feedback_.sequence + 1U;
    Sample.valid = true;
    Feedback_ = Sample;
}
