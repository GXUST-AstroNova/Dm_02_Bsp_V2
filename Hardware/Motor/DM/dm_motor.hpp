#pragma once

#include "motor_can.hpp"
#include "dm_address.hpp"
#include <limits>

struct MitTarget {
    float position_rad{};
    float velocity_rad_s{};
    float kp{};
    float kd{};
    float torque_ff_nm{};
};

enum class DmCanMode { BusDefault, Classic, FdBrs };

// Register both 11-bit CAN identifiers before enable() and cyclic sendAll().
class DmMotor : public Motor {
public:
    static constexpr float kPMax = 12.5664f;
    static constexpr float kVMax = 45.0f;
    ~DmMotor() override;

    [[nodiscard]] bool init(DmCanId CommandId, DmCanId FeedbackId,
                            DmCanMode mode = DmCanMode::BusDefault) noexcept;
    // Convenience for models constructed with both IDs.
    [[nodiscard]] bool init(DmCanMode mode = DmCanMode::BusDefault) noexcept;
    // Permanently suppress new TX frames from this instance; feedback remains active.
    void setObserveOnly() noexcept;
    bool enable() noexcept override;
    bool disable() noexcept override;
    bool clearFault() noexcept;
    bool setTorque(float torque_nm) noexcept override;
    bool setMit(const MitTarget& target) noexcept;
    bool setTorqueLimit(float limit_nm) noexcept;  // clamps only the feed-forward command

    static SendResult sendAll() noexcept;
    static bool dispatch(FDCAN_HandleTypeDef* bus, uint16_t feedback_id,
                         const motor_can::Payload& data, bool fd_brs) noexcept;

protected:
    DmMotor(FDCAN_HandleTypeDef* bus, float t_max) noexcept;
    DmMotor(FDCAN_HandleTypeDef* bus, float t_max, DmCanId CommandId, DmCanId FeedbackId) noexcept;

    template<float TorqueMax>
    static consteval float checkedTorqueMax() {
        static_assert(TorqueMax > 0 && TorqueMax <= std::numeric_limits<float>::max(),
                      "Set a finite, positive kTMax for this DM motor model");
        return TorqueMax;
    }

private:
    struct Registration {
        DmMotor* motor{};
        uint16_t command_id{};
        uint16_t feedback_id{};
        bool fd_brs{};
    };
    static std::array<Registration, 48> motors_;
    Registration* registration_{};
    bool registerMotor(uint16_t command_id, uint16_t feedback_id, DmCanMode mode) noexcept;
    bool specialCommand(uint8_t opcode) noexcept;
    bool cacheTarget(const MitTarget& target, float limit_nm) noexcept;
    void receive(const motor_can::Payload& data) noexcept;

    FDCAN_HandleTypeDef* const bus_;
    static constexpr uint16_t kNoPreset = 0xffff;
    static constexpr std::uint32_t kEnableHeartbeatMs = 1000U;
    static constexpr std::uint32_t kFaultClearRetryMs = 1000U;
    const uint16_t preset_command_id_ = kNoPreset;
    const uint16_t preset_feedback_id_ = kNoPreset;
    const float t_max_;
    float torque_limit_;
    MitTarget Target_{};
    motor_can::Payload payload_{};
    float last_position_rad_{};
    bool enabled_{};
    bool observe_only_{};
    // 反馈帧不表示使能是否成功；至少尝试过一次使能后由 sendAll 每秒重发 0xFC。
    bool enable_heartbeat_armed_{};
    std::uint32_t enable_heartbeat_due_ms_{};
    // 最近一帧反馈仍是故障码。首次进入故障时立即安排清错，此后按周期节流重试。
    bool fault_latched_{};
    std::uint32_t fault_clear_due_ms_{};
};
