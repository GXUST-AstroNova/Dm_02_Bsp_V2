#include "dm_motor.hpp"
#include "irq_guard.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace {
constexpr float kPi = std::numbers::pi_v<float>;

uint16_t encode(float value, float low, float high, uint16_t top) noexcept {
    const float fraction = (std::clamp(value, low, high) - low) / (high - low);
    return static_cast<uint16_t>(std::lround(fraction * top));
}

float decode(unsigned raw, float limit, unsigned top) noexcept {
    return (2.0f * raw / top - 1.0f) * limit;
}

float wrappedAngle(float value) noexcept {
    float angle = std::remainder(value, 2.0f * kPi);
    return angle >= kPi ? angle - 2.0f * kPi : angle;
}
} // namespace

std::array<DmMotor::Registration, 48> DmMotor::motors_{};

DmMotor::DmMotor(FDCAN_HandleTypeDef* bus, float t_max) noexcept
    : bus_(bus), t_max_(t_max), torque_limit_(t_max) {}

DmMotor::DmMotor(FDCAN_HandleTypeDef* bus, float t_max, DmCanId CommandId, DmCanId FeedbackId) noexcept
    : bus_(bus), preset_command_id_(CommandId.value()), preset_feedback_id_(FeedbackId.value()),
      t_max_(t_max), torque_limit_(t_max) {}

bool DmMotor::init(DmCanMode mode) noexcept {
    return preset_command_id_ != kNoPreset && registerMotor(preset_command_id_, preset_feedback_id_, mode);
}

bool DmMotor::init(DmCanId CommandId, DmCanId FeedbackId, DmCanMode mode) noexcept {
    if (preset_command_id_ != kNoPreset &&
        (preset_command_id_ != CommandId.value() || preset_feedback_id_ != FeedbackId.value())) return false;
    return registerMotor(CommandId.value(), FeedbackId.value(), mode);
}

bool DmMotor::registerMotor(uint16_t command_id, uint16_t feedback_id, DmCanMode mode) noexcept {
    if (!bus_ || !std::isfinite(t_max_) || t_max_ <= 0) return false;

    const bool fd_brs = mode == DmCanMode::BusDefault ? motor_can::usesFdBrs(bus_)
                                                       : mode == DmCanMode::FdBrs;
    if (fd_brs && !motor_can::usesFdBrs(bus_)) return false;
    IrqGuard Guard;
    if (registration_) {
        return registration_->command_id == command_id && registration_->feedback_id == feedback_id &&
               registration_->fd_brs == fd_brs;
    }
    Registration* free_slot = nullptr;
    for (auto& entry : motors_) {
        if (!entry.motor) {
            if (!free_slot) free_slot = &entry;
            continue;
        }
        if (entry.motor->bus_ != bus_) continue;
        // A shared Master ID is valid if the embedded motor ID distinguishes each reply.
        if (entry.command_id == command_id) return false;
        if (entry.feedback_id == feedback_id && (entry.command_id & 15) == (command_id & 15)) return false;
    }
    if (!free_slot) return false;
    cacheTarget({}, torque_limit_);
    *free_slot = {this, command_id, feedback_id, fd_brs};
    registration_ = free_slot;
    return true;
}

DmMotor::~DmMotor() {
    IrqGuard Guard;
    if (registration_) *registration_ = {};
}

void DmMotor::setObserveOnly() noexcept {
    IrqGuard Guard;
    observe_only_ = true;
    enabled_ = false;
    enable_heartbeat_armed_ = false;
    enable_heartbeat_due_ms_ = 0U;
}

bool DmMotor::specialCommand(uint8_t opcode) noexcept {
    if (observe_only_) return false;
    motor_can::Payload bytes{};
    bytes.fill(0xff);
    bytes.back() = opcode;
    return registration_ && motor_can::enqueue(bus_, registration_->command_id, bytes, registration_->fd_brs);
}

bool DmMotor::enable() noexcept {
    IrqGuard Guard;
    if (observe_only_) return false;
    // 调用过 enable() 就进入周期使能，即使本次命令因发送队列满等原因未能入队。
    enable_heartbeat_armed_ = true;
    enable_heartbeat_due_ms_ = HAL_GetTick() + kEnableHeartbeatMs;
    if (!specialCommand(0xfc)) return false;
    enabled_ = true;
    return true;
}

bool DmMotor::disable() noexcept {
    IrqGuard Guard;
    enabled_ = false;
    // 显式失能停止周期使能；再次调用 enable() 才会重新开启。
    enable_heartbeat_armed_ = false;
    enable_heartbeat_due_ms_ = 0U;
    if (registration_) cacheTarget({}, torque_limit_);
    return specialCommand(0xfd);
}

bool DmMotor::clearFault() noexcept {
    IrqGuard Guard;
    return specialCommand(0xfb);
}

bool DmMotor::setTorque(float torque_nm) noexcept {
    return setMit({.torque_ff_nm = torque_nm});
}

bool DmMotor::setMit(const MitTarget& target) noexcept {
    if (!std::isfinite(target.position_rad) || !std::isfinite(target.velocity_rad_s) ||
        !std::isfinite(target.kp) || !std::isfinite(target.kd) ||
        !std::isfinite(target.torque_ff_nm)) return false;
    IrqGuard Guard;
    if (!registration_ || observe_only_) return false;
    return cacheTarget(target, torque_limit_);
}

bool DmMotor::setTorqueLimit(float limit_nm) noexcept {
    if (!std::isfinite(limit_nm) || limit_nm < 0 || limit_nm > t_max_) return false;
    IrqGuard Guard;
    return registration_ && !observe_only_ && cacheTarget(Target_, limit_nm);
}

bool DmMotor::cacheTarget(const MitTarget& target, float limit_nm) noexcept {
    const unsigned p = encode(target.position_rad, -kPMax, kPMax, 65535);
    const unsigned v = encode(target.velocity_rad_s, -kVMax, kVMax, 4095);
    const unsigned kp = encode(target.kp, 0, 500, 4095);
    const unsigned kd = encode(target.kd, 0, 5, 4095);
    const float ff = std::clamp(target.torque_ff_nm, -limit_nm, limit_nm);
    const unsigned t = encode(ff, -t_max_, t_max_, 4095);
    motor_can::Payload bytes{uint8_t(p >> 8), uint8_t(p), uint8_t(v >> 4), uint8_t((v << 4) | (kp >> 8)),
                             uint8_t(kp), uint8_t(kd >> 4), uint8_t((kd << 4) | (t >> 8)), uint8_t(t)};
    // Seven FF bytes followed by FB..FE are management commands, including encoder zero.
    if (bytes.back() >= 0xfb && bytes.back() <= 0xfe &&
        std::all_of(bytes.begin(), bytes.end() - 1, [](uint8_t b) { return b == 0xff; })) return false;
    Target_ = target;
    torque_limit_ = limit_nm;
    payload_ = bytes;
    return true;
}

SendResult DmMotor::sendAll() noexcept {
    SendResult Result{};
    const std::uint32_t now = HAL_GetTick();
    for (const auto& entry : motors_) {
        IrqGuard Guard;
        auto* motor = entry.motor;
        if (!motor || motor->observe_only_) continue;
        // 反馈帧不携带“使能成功”状态。曾调用过 enable() 的电机每秒无条件
        // 重发一次 0xFC；不等待反馈，也不因某帧的电机状态高四位停止。
        // 仍处于自动使能状态时，故障反馈触发自动清错（0xFB）：先清错再立即
        // 补发 0xFC。故障未消失则按 kFaultClearRetryMs 节流重试，避免每帧
        // 反馈都往总线灌清错命令。
        if (motor->fault_latched_ && motor->enable_heartbeat_armed_ &&
            static_cast<std::uint32_t>(now - motor->fault_clear_due_ms_) <
                (1U << 31)) {
            ++Result.attempted_frames;
            if (motor->specialCommand(0xfb)) {
                ++Result.queued_frames;
                // 清错成功后立即补发 0xFC：把周期使能的到期时间提前到本拍。
                motor->enable_heartbeat_due_ms_ = now;
            }
            motor->fault_clear_due_ms_ = now + kFaultClearRetryMs;
        }
        if (motor->enable_heartbeat_armed_ &&
            static_cast<std::uint32_t>(now - motor->enable_heartbeat_due_ms_) <
                (1U << 31)) {
            ++Result.attempted_frames;
            if (motor->specialCommand(0xfc)) {
                ++Result.queued_frames;
                motor->enabled_ = true;
            }
            motor->enable_heartbeat_due_ms_ = now + kEnableHeartbeatMs;
        }
        if (!motor->enabled_) continue;
        ++Result.attempted_frames;
        Result.queued_frames += motor_can::enqueue(motor->bus_, entry.command_id, motor->payload_, entry.fd_brs);
    }
    return Result;
}

bool DmMotor::dispatch(FDCAN_HandleTypeDef* bus, uint16_t feedback_id,
                       const motor_can::Payload& bytes, bool fd_brs) noexcept {
    IrqGuard Guard;
    for (const auto& entry : motors_) {
        auto* motor = entry.motor;
        if (motor && motor->bus_ == bus && entry.fd_brs == fd_brs && entry.feedback_id == feedback_id &&
            (entry.command_id & 15) == (bytes[0] & 15)) {
            motor->receive(bytes);
            return true;
        }
    }
    return false;
}

void DmMotor::receive(const motor_can::Payload& data) noexcept {
    const float position = decode((data[1] << 8) | data[2], kPMax, 65535);
    if (Feedback_.valid) {
        // Unwrap the native MIT position range before folding any mechanical turn.
        // Successive valid samples must be less than half a mechanical turn apart.
        const float delta = std::remainder(position - last_position_rad_, 2.0f * kPMax);
        Feedback_.multi_turn_rad += wrappedAngle(delta);
    } else {
        Feedback_.multi_turn_rad = position;
    }
    last_position_rad_ = position;
    Feedback_.single_turn_rad = wrappedAngle(position);
    Feedback_.velocity_rad_s = decode((data[3] << 4) | (data[4] >> 4), kVMax, 4095);
    Feedback_.torque_nm = decode(((data[4] & 15) << 8) | data[5], t_max_, 4095);
    Feedback_.last_rx_ms = HAL_GetTick();
    Feedback_.valid = true;
    // 高四位是状态/错误码；只有故障码才撤销当前输出并触发自动清错。
    if ((data[0] >> 4) >= 8U) {
        enabled_ = false;
        cacheTarget({}, torque_limit_);
        if (!fault_latched_) {
            fault_latched_ = true;
            fault_clear_due_ms_ = HAL_GetTick();
        }
    } else {
        fault_latched_ = false;
    }
}
