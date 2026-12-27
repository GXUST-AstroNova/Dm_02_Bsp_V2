#include "base_rc_receiver.h"
#include "irq_guard.hpp"
#include <algorithm>

RcSnapshot RcReceiver::snapshot() const noexcept {
    IrqGuard Guard;
    return Frame_;
}

float RcReceiver::channel(std::size_t index) const noexcept {
    return snapshot().normalised(index);
}

bool RcReceiver::online(uint32_t timeout_ms) const noexcept {
    IrqGuard Guard;
    return Frame_.count != 0 && HAL_GetTick() - Frame_.last_update_tick < timeout_ms;
}

RcReceiver::RcReceiver(uint16_t lo, uint16_t mid, uint16_t hi) noexcept {
    Frame_.raw_min = lo;
    Frame_.raw_mid = mid;
    Frame_.raw_max = hi;
}

void RcReceiver::setReady(bool ready) noexcept {
    IrqGuard Guard;
    Frame_.ready = ready;
}

void RcReceiver::markUpdated(const uint16_t *channels, uint8_t count,
                             bool failsafe, bool frame_lost) noexcept {
    if (!channels) return;
    IrqGuard Guard;
    Frame_.count = std::min(count, kMaxChannels);
    std::copy_n(channels, Frame_.count, Frame_.channels);
    Frame_.failsafe = failsafe;
    Frame_.frame_lost = frame_lost;
    Frame_.last_update_tick = HAL_GetTick();
    ++Frame_.update_count;
}
