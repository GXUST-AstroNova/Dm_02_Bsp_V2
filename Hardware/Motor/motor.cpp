#include "motor.hpp"
#include "irq_guard.hpp"

MotorFeedback Motor::feedback() const noexcept {
    IrqGuard Guard;
    return Feedback_;
}
