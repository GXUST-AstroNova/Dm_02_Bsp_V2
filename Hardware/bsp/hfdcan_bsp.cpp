#include "hfdcan_bsp.h"
#include "irq_guard.hpp"
#include "dm_motor.hpp"
#include "m3508.hpp"
#include <algorithm>

namespace {
struct FdSubscription {
    FDCAN_HandleTypeDef* bus;
    uint32_t id;
    void* context;
    can_bus::FdReceiver receive;
};
std::array<FdSubscription, 8> fd_subscriptions{};

bool dispatchFd(FDCAN_HandleTypeDef* bus, const FDCAN_RxHeaderTypeDef& header,
                const std::array<uint8_t, 64>& buffer) noexcept {
    if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME ||
        header.FDFormat != FDCAN_FD_CAN || header.DataLength >= can_bus::kFdLengths.size() ||
        header.BitRateSwitch != (motor_can::usesFdBrs(bus) ? FDCAN_BRS_ON : FDCAN_BRS_OFF)) return false;
    for (const auto& entry : fd_subscriptions) {
        if (entry.bus == bus && entry.id == header.Identifier) {
            entry.receive(entry.context, std::span(buffer).first(can_bus::kFdLengths[header.DataLength]));
            return true;
        }
    }
    return false;
}

uint32_t rxNotification(FDCAN_HandleTypeDef* bus) noexcept {
    return bus->Init.RxFifo0ElmtsNbr ? FDCAN_IT_RX_FIFO0_NEW_MESSAGE : FDCAN_IT_RX_FIFO1_NEW_MESSAGE;
}

bool startWithInterrupt(FDCAN_HandleTypeDef* bus) noexcept {
    if (HAL_FDCAN_Start(bus) != HAL_OK) return false;
    if (HAL_FDCAN_ActivateNotification(bus, rxNotification(bus) | FDCAN_IT_BUS_OFF, 0) == HAL_OK) {
        return true;
    }
    HAL_FDCAN_Stop(bus);
    return false;
}

void drain(FDCAN_HandleTypeDef* bus, uint32_t fifo) noexcept {
    // FDCAN2 FIFO1 holds up to 64 bytes. HAL copies before we can inspect the DLC.
    std::array<uint8_t, 64> buffer{};
    FDCAN_RxHeaderTypeDef Header{};
    while (HAL_FDCAN_GetRxFifoFillLevel(bus, fifo)) {
        if (HAL_FDCAN_GetRxMessage(bus, fifo, &Header, buffer.data()) != HAL_OK) break;
        if (dispatchFd(bus, Header, buffer)) continue;
        if (Header.IdType != FDCAN_STANDARD_ID || Header.RxFrameType != FDCAN_DATA_FRAME ||
            Header.DataLength != FDCAN_DLC_BYTES_8) continue;
        const bool classic = Header.FDFormat == FDCAN_CLASSIC_CAN && Header.BitRateSwitch == FDCAN_BRS_OFF;
        const bool fd_brs = Header.FDFormat == FDCAN_FD_CAN && Header.BitRateSwitch == FDCAN_BRS_ON;
        motor_can::Payload payload{};
        std::copy_n(buffer.begin(), payload.size(), payload.begin());
        if (classic && DjiMotorGroup::dispatch(bus, Header.Identifier, payload)) continue;
        if (fd_brs || classic) {
            DmMotor::dispatch(bus, Header.Identifier, payload, fd_brs);
        }
    }
}
} // namespace

bool can_bus::subscribeFd(FDCAN_HandleTypeDef& bus, uint32_t id, void* context, FdReceiver receive) noexcept {
    if (!context || !receive || id > 0x7ff || bus.Init.FrameFormat == FDCAN_FRAME_CLASSIC) return false;
    IrqGuard Guard;
    FdSubscription* freeSlot = nullptr;
    for (auto& entry : fd_subscriptions) {
        if ((entry.bus == &bus && entry.id == id) || entry.context == context) {
            return false;
        }
        if (!entry.bus && !freeSlot) freeSlot = &entry;
    }
    if (freeSlot) *freeSlot = {&bus, id, context, receive};
    return freeSlot != nullptr;
}

void can_bus::unsubscribeFd(void* context) noexcept {
    IrqGuard Guard;
    for (auto& entry : fd_subscriptions) {
        if (entry.context == context) entry = {};
    }
}

uint32_t can_bus::txSlots(FDCAN_HandleTypeDef& bus) noexcept {
    return HAL_FDCAN_GetTxFifoFreeLevel(&bus);
}

bool can_bus::enqueueFd(FDCAN_HandleTypeDef& bus, uint32_t id, std::span<const uint8_t, 64> buffer,
                        uint8_t length) noexcept {
    const auto dlc = std::find(kFdLengths.begin(), kFdLengths.end(), length);
    if (dlc == kFdLengths.end() || id > 0x7ff || bus.Init.FrameFormat == FDCAN_FRAME_CLASSIC ||
        bus.Init.TxElmtSize * 4U < length + 8U) return false;
    FDCAN_TxHeaderTypeDef Header{};
    Header.Identifier = id;
    Header.IdType = FDCAN_STANDARD_ID;
    Header.TxFrameType = FDCAN_DATA_FRAME;
    Header.DataLength = static_cast<uint32_t>(dlc - kFdLengths.begin());
    Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    Header.BitRateSwitch = motor_can::usesFdBrs(&bus) ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    Header.FDFormat = FDCAN_FD_CAN;
    Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    IrqGuard Guard;
    const bool queued = HAL_FDCAN_AddMessageToTxFifoQ(&bus, &Header, buffer.data()) == HAL_OK;
    return queued;
}

bool can_bus::start(FDCAN_HandleTypeDef* bus) noexcept {
    if (!bus || (!bus->Init.RxFifo0ElmtsNbr && !bus->Init.RxFifo1ElmtsNbr)) return false;
    if (motor_can::usesFdBrs(bus)) {
        // Secondary sample point offset in FDCAN kernel clock periods (12 at 5 Mbit/s).
        const uint32_t offset = bus->Init.DataPrescaler * (1 + bus->Init.DataTimeSeg1);
        if (HAL_FDCAN_ConfigTxDelayCompensation(bus, offset, 0) != HAL_OK ||
            HAL_FDCAN_EnableTxDelayCompensation(bus) != HAL_OK) return false;
    }
    FDCAN_FilterTypeDef Filter{};
    Filter.IdType = FDCAN_STANDARD_ID;
    Filter.FilterType = FDCAN_FILTER_MASK;
    Filter.FilterConfig = bus->Init.RxFifo0ElmtsNbr ? FDCAN_FILTER_TO_RXFIFO0 : FDCAN_FILTER_TO_RXFIFO1;
    return HAL_FDCAN_ConfigFilter(bus, &Filter) == HAL_OK &&
           HAL_FDCAN_ConfigGlobalFilter(bus, FDCAN_REJECT, FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
           startWithInterrupt(bus);
}

bool can_bus::Soft_Restart(FDCAN_HandleTypeDef* bus) noexcept {
    if (!bus) return false;
    if (bus->State == HAL_FDCAN_STATE_BUSY) {
        HAL_FDCAN_AbortTxRequest(bus, 0xffffffffu);
        if (HAL_FDCAN_Stop(bus) != HAL_OK) return false;
    }
    return startWithInterrupt(bus);
}

bool can_bus::Hard_Restart(FDCAN_HandleTypeDef* bus) noexcept {
    return bus && HAL_FDCAN_DeInit(bus) == HAL_OK && HAL_FDCAN_Init(bus) == HAL_OK && start(bus);
}

extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* bus, uint32_t flags) {
    if (flags & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) drain(bus, FDCAN_RX_FIFO0);
}

extern "C" void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef* bus, uint32_t flags) {
    if (flags & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) drain(bus, FDCAN_RX_FIFO1);
}

// Bus_Off is recovered in place. Clearing CCCR.INIT (HAL_FDCAN_Start) puts the
// controller back into the bus-off recovery sequence: it waits for 129
// occurrences of 11 recessive bits, then resumes transmission on its own.
// Soft_Restart aborts the stale Tx requests first, so no queued motor command is
// replayed onto the bus after the fault. If the restart itself fails (the HAL
// state machine drops to ERROR after a Stop timeout), the bus stays silent and
// the application has to escalate to can_bus::Hard_Restart.
extern "C" void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef* bus, uint32_t flags) {
    if (flags & FDCAN_IT_BUS_OFF) {
        (void)can_bus::Soft_Restart(bus);
    }
}
