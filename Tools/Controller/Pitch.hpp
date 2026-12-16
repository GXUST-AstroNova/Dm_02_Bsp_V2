#pragma once

#include "pid.hpp"

namespace gimbal
{

// 俯仰轴控制律（控制律/方法层）：只做 SI 单位下的角度/速度闭环与重力补偿，
// 不接触电机和总线。电机使能、反馈有效性判断与力矩下发由业务层 Gimbal 负责。
// 新增 yaw 轴可参照本类实现同名的 IsEnabled/Start/Stop/SetRate/Update 接口。
class Pitch
{
public:
    // 仅用于构造的整定参数，速度环增益最终只保存在 speed_pid_ 对象中。
    struct Config
    {
        float direction = 1.0f;
        float zero_offset = 0.0f;
        float min_angle = -0.6f;
        float max_angle = 0.6f;

        float gravity_amp = 0.30f;
        float gravity_peak = 0.0f;

        float control_dt = 0.001f;
        float angle_kp = 6.0f;
        float max_speed = 6.0f;
        float speed_kp = 0.40f;
        float speed_ki = 0.0f;
        float speed_kd = 0.004f;
        float speed_i_limit = 0.5f;
        float max_torque = 3.0f;
    };

    Pitch();
    explicit Pitch(const Config& cfg);

    // 以当前电机原始角为目标起点启动控制律，并清空速度环状态。
    void Start(float raw_angle_rad);
    void Stop();
    void SetRate(float rate);

    // 每个控制周期调用：输入电机原始角/角速度和反馈是否有效，返回力矩指令（N·m）。
    // 未启动或反馈无效时返回 0，并清掉上一次力矩指令。
    float Update(float raw_angle_rad, float raw_velocity_rad_s, bool feedback_valid);

    bool IsEnabled() const { return enabled_; }

    // 调试/探针读取，不改变控制状态。
    float Angle(float raw_angle_rad) const;
    const PositionalPID& SpeedPid() const { return speed_pid_; }
    float TargetAngle() const { return target_angle_; }
    float RateCommand() const { return rate_cmd_; }
    float TorqueCommand() const { return torque_cmd_; }

private:
    float direction_;
    float zero_offset_;
    float min_angle_;
    float max_angle_;
    float gravity_amp_;
    float gravity_peak_;
    float control_dt_;
    float angle_kp_;
    float max_speed_;
    float max_torque_;

    PositionalPID speed_pid_;

    float target_angle_ = 0.0f;
    float rate_cmd_ = 0.0f;
    float torque_cmd_ = 0.0f;
    bool enabled_ = false;
};

}
