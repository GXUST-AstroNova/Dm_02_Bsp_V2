#include "Pitch.hpp"

#include <algorithm>
#include <cmath>

namespace gimbal
{

Pitch::Pitch()
    : Pitch(Config{})
{}

Pitch::Pitch(const Config& cfg)
    : direction_(cfg.direction),
      zero_offset_(cfg.zero_offset),
      min_angle_(cfg.min_angle),
      max_angle_(cfg.max_angle),
      gravity_amp_(cfg.gravity_amp),
      gravity_peak_(cfg.gravity_peak),
      control_dt_(cfg.control_dt),
      angle_kp_(cfg.angle_kp),
      max_speed_(cfg.max_speed),
      max_torque_(cfg.max_torque),
      speed_pid_(cfg.speed_kp, cfg.speed_ki, cfg.speed_kd,
                 cfg.speed_i_limit, cfg.control_dt, cfg.max_torque)
{}

float Pitch::Angle(float raw_angle_rad) const
{
    return direction_ * (raw_angle_rad - zero_offset_);
}

void Pitch::Start(float raw_angle_rad)
{
    target_angle_ = std::clamp(Angle(raw_angle_rad), min_angle_, max_angle_);
    rate_cmd_ = 0.0f;
    torque_cmd_ = 0.0f;
    speed_pid_.Reset();
    enabled_ = true;
}

void Pitch::Stop()
{
    enabled_ = false;
    rate_cmd_ = 0.0f;
    torque_cmd_ = 0.0f;
    speed_pid_.Reset();
}

void Pitch::SetRate(float rate)
{
    if (!std::isfinite(rate)) rate = 0.0f;
    rate_cmd_ = std::clamp(rate, -max_speed_, max_speed_);
}

float Pitch::Update(float raw_angle_rad, float raw_velocity_rad_s, bool feedback_valid)
{
    if (!enabled_ || !feedback_valid)
    {
        // 反馈丢失时不再保持上一次力矩指令。
        torque_cmd_ = 0.0f;
        return torque_cmd_;
    }

    const float angle = Angle(raw_angle_rad);
    const float velocity = direction_ * raw_velocity_rad_s;

    const float next = std::clamp(target_angle_ + rate_cmd_ * control_dt_,
                                  min_angle_, max_angle_);
    const float applied_rate = (next - target_angle_) / control_dt_;
    target_angle_ = next;

    float rate_target = applied_rate + angle_kp_ * (target_angle_ - angle);
    rate_target = std::clamp(rate_target, -max_speed_, max_speed_);

    const float gravity = gravity_amp_ * std::cos(angle - gravity_peak_);
    const float torque = gravity + speed_pid_.Calculate(rate_target, velocity);
    torque_cmd_ = std::clamp(torque, -max_torque_, max_torque_);
    return torque_cmd_;
}

}
