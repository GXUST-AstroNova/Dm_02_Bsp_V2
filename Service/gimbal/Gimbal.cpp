#include "Gimbal.hpp"

namespace gimbal
{
namespace
{

template<typename Law>
void RunAxis(Dm4310& motor, Law& law, float rate_cmd, bool link_ok, bool enable)
{
    if (enable && !law.IsEnabled())
    {
        const MotorFeedback fb = motor.feedback();
        if (!fb.valid)
        {
            motor.setTorque(0.0f);
            return;
        }
        law.Start(static_cast<float>(fb.multi_turn_rad));
        if (!motor.enable())
        {
            law.Stop();
            motor.setTorque(0.0f);
            return;
        }
        motor.setTorque(0.0f);
    }
    else if (!enable && law.IsEnabled() && link_ok)
    {
        law.Stop();
        motor.disable();
        return;
    }

    if (!law.IsEnabled()) return;

    law.SetRate(enable ? rate_cmd : 0.0f);

    const MotorFeedback fb = motor.feedback();
    const float torque = law.Update(static_cast<float>(fb.multi_turn_rad),
                                    fb.velocity_rad_s, fb.valid);
    motor.setTorque(torque);
}

}

Gimbal::Gimbal(UART_HandleTypeDef* rc_uart, FDCAN_HandleTypeDef* pitch_bus)
    : rc_input_(rc_uart),
      pitch_motor_(pitch_bus, DmCanId{kPitchCanId}, DmCanId{kPitchMasterId}),
      pitch_()
{}

bool Gimbal::Init()
{
    (void)rc_input_.Init();
    ready_ = pitch_motor_.init(DmCanMode::BusDefault);
    return ready_;
}

void Gimbal::Loop()
{
    rc_input_.Loop();
}

void Gimbal::TimerCallback()
{
    if (!ready_) return;

    rc_state_ = rc_input_.Read();
    const bool link_ok = rc_state_.online && !rc_state_.failsafe;
    const bool enable = link_ok && rc_state_.enable;

    RunAxis(pitch_motor_, pitch_, rc_state_.pitch_rate, link_ok, enable);


}
