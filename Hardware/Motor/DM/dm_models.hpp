#pragma once
#include "dm_motor.hpp"

// Set each kTMax to the torque range configured in that model's drive (N·m).
// Constructing a model whose kTMax is unset is a compile-time error.
class Dm4310 final : public DmMotor {
public:
    static constexpr float kTMax = 10.0f;

    template<float Max = kTMax>
    explicit Dm4310(FDCAN_HandleTypeDef* bus) noexcept : DmMotor(bus, checkedTorqueMax<Max>()) {}

    template<float Max = kTMax>
    Dm4310(FDCAN_HandleTypeDef* bus, DmCanId command_id, DmCanId feedback_id) noexcept
        : DmMotor(bus, checkedTorqueMax<Max>(), command_id, feedback_id) {}
};

class Dm4340 final : public DmMotor {
public:
    static constexpr float kTMax = 28.0f;

    template<float Max = kTMax>
    explicit Dm4340(FDCAN_HandleTypeDef* bus) noexcept : DmMotor(bus, checkedTorqueMax<Max>()) {}

    template<float Max = kTMax>
    Dm4340(FDCAN_HandleTypeDef* bus, DmCanId command_id, DmCanId feedback_id) noexcept
        : DmMotor(bus, checkedTorqueMax<Max>(), command_id, feedback_id) {}
};

class Dm8009p final : public DmMotor {
public:
    static constexpr float kTMax = 40.0f;

    template<float Max = kTMax>
    explicit Dm8009p(FDCAN_HandleTypeDef* bus) noexcept : DmMotor(bus, checkedTorqueMax<Max>()) {}

    template<float Max = kTMax>
    Dm8009p(FDCAN_HandleTypeDef* bus, DmCanId command_id, DmCanId feedback_id) noexcept
        : DmMotor(bus, checkedTorqueMax<Max>(), command_id, feedback_id) {}
};

class Dm10010 final : public DmMotor {
public:
    static constexpr float kTMax = 0.0f;

    template<float Max = kTMax>
    explicit Dm10010(FDCAN_HandleTypeDef* bus) noexcept : DmMotor(bus, checkedTorqueMax<Max>()) {}

    template<float Max = kTMax>
    Dm10010(FDCAN_HandleTypeDef* bus, DmCanId command_id, DmCanId feedback_id) noexcept
        : DmMotor(bus, checkedTorqueMax<Max>(), command_id, feedback_id) {}
};
