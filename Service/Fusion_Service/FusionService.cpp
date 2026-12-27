#include "FusionService.hpp"

#include <cmath>

FusionService::FusionService(float sample_rate_hz, FusionRemapAlignment mounting) noexcept
    : mounting_(mounting), configured_(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f) {
    if (configured_) {
        FusionAhrsInitialise(&Ahrs_);
        auto Settings = fusionAhrsDefaultSettings;
        Settings.sampleRate = sample_rate_hz;
        FusionAhrsSetSettings(&Ahrs_, &Settings);
    }
}

bool FusionService::update(const ImuFeedback& sample) noexcept {
    if (!configured_ || !sample.valid) return false;

    const std::uint32_t elapsed_ms = sample.sample_time_ms - last_sample_ms_;
    if (have_sample_) {
        // Forward deltas occupy the lower half of each wrapping counter's range.
        const std::uint32_t seq_delta = sample.sequence - last_sequence_;
        constexpr std::uint32_t kHalfRange = 1u << 31;
        if (seq_delta == 0 || seq_delta >= kHalfRange || elapsed_ms == 0 || elapsed_ms >= kHalfRange)
            return false;
    }

    FusionVector Accel{}, Gyro{};
    for (unsigned i = 0; i < 3; ++i) {
        Accel.array[i] = sample.accel_m_s2[i] / 9.80665f;
        Gyro.array[i] = FusionRadiansToDegrees(sample.gyro_rad_s[i]);
        if (!std::isfinite(Accel.array[i]) || !std::isfinite(Gyro.array[i])) return false;
    }

    last_sequence_ = sample.sequence;
    last_sample_ms_ = sample.sample_time_ms;
    if (!have_sample_ || elapsed_ms > Imu::kDefaultTimeoutMs) {
        have_sample_ = true;
        return false;
    }

    FusionAhrsSetSamplePeriod(&Ahrs_, static_cast<float>(elapsed_ms) * 0.001f);
    FusionAhrsUpdateNoMagnetometer(&Ahrs_, FusionRemap(Gyro, mounting_), FusionRemap(Accel, mounting_));
    const auto Angles = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&Ahrs_)).angle;
    Attitude_ = {FusionDegreesToRadians(Angles.roll), FusionDegreesToRadians(Angles.pitch),
                 FusionDegreesToRadians(Angles.yaw), true};
    return true;
}
