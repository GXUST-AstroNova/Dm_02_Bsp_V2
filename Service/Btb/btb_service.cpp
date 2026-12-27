#include "btb_service.hpp"
#include <array>

BtbService::BtbService(FDCAN_HandleTypeDef& bus, BtbMessageBase& message) noexcept
    : bus_(bus), message_(message), State_{bus, message} {}

BtbService::~BtbService() {
    if (State_.registered) can_bus::unsubscribeFd(this);
}

bool BtbService::init() noexcept {
    if (State_.registered) return true;
    State_.registered = can_bus::subscribeFd(bus_, message_.canId(), this,
        [](void* context, std::span<const std::uint8_t> frame) noexcept {
            static_cast<BtbService*>(context)->receive(frame);
        });
    return State_.registered;
}

bool BtbService::send() noexcept {
    std::array<std::uint8_t, btb::kMaxPayload> storage;
    if (!State_.registered || message_.payloadSize() > storage.size()) {
        ++State_.tx_errors;
        return false;
    }
    const auto payload = std::span(storage).first(message_.payloadSize());
    if (!message_.encode(payload)) {
        ++State_.tx_errors;
        return false;
    }
    const auto count = btb::frameCount(payload.size());
    if (!count || count > can_bus::txSlots(bus_)) {
        ++State_.tx_errors;
        return false;
    }
    std::array<std::uint8_t, 64> frame{};
    for (unsigned i = 0; i < count; ++i) {
        const auto length = btb::encodeFrame(i, payload, frame);
        if (!can_bus::enqueueFd(bus_, message_.canId(), frame, length)) {
            ++State_.tx_errors;
            return false;
        }
        ++State_.tx_frames;
    }
    ++State_.tx_messages;
    return true;
}

void BtbService::receive(std::span<const std::uint8_t> frame) noexcept {
    ++State_.rx_frames;
    const auto now = HAL_GetTick();
    const auto buffer = message_.buffer();
    const auto result = Rx_.receive(frame, buffer, now);
    if (result == btb::Reassembler::Result::incomplete) return;
    if (result == btb::Reassembler::Result::error || !message_.decode(buffer)) {
        ++State_.rx_errors;
        return;
    }
    State_.last_rx_ms = now;
    State_.has_data = true;
    ++State_.rx_messages;
}

BtbService::Probe BtbService::probe() const noexcept {
    IrqGuard Guard;
    Probe Snapshot = State_;
    Snapshot.awaiting_second_frame = Rx_.pending(HAL_GetTick());
    return Snapshot;
}

bool BtbService::online(std::uint32_t timeout_ms) const noexcept {
    const auto Snapshot = probe();
    return Snapshot.has_data && HAL_GetTick() - Snapshot.last_rx_ms <= timeout_ms;
}
