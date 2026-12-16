#pragma once

#include <cstdint>

#include "Pitch.hpp"
#include "dm_models.hpp"
#include "transmission.hpp"

namespace gimbal
{
{
public:
    static constexpr uint16_t kPitchCanId = 0x01;
    static constexpr uint16_t kPitchMasterId = 0x00;

    struct Probe
    {
        const RcState& rc;
        const Pitch& pitch;
        const Dm4310& pitch_motor;
    };

    Gimbal(UART_HandleTypeDef* rc_uart, FDCAN_HandleTypeDef* pitch_bus);

    bool Init();
    void Loop();
    void TimerCallback();

    Probe probe() const noexcept { return {rc_state_, pitch_, pitch_motor_}; }

private:
    transmission rc_input_;
    Dm4310 pitch_motor_;
    Pitch pitch_;
    RcState rc_state_{};
    bool ready_ = false;
};

}
