#pragma once

#include "fdcan.h"
#include "motor.hpp"
#include <array>

namespace motor_can {
using Payload = std::array<uint8_t, 8>;

inline bool usesFdBrs(const FDCAN_HandleTypeDef* bus) noexcept {
    return bus->Init.FrameFormat == FDCAN_FRAME_FD_BRS;
}

inline bool enqueue(FDCAN_HandleTypeDef* bus, uint16_t id, const Payload& data,
                    bool fd_brs = false) noexcept {
    FDCAN_TxHeaderTypeDef Header{};
    Header.Identifier = id;
    Header.IdType = FDCAN_STANDARD_ID;
    Header.TxFrameType = FDCAN_DATA_FRAME;
    Header.DataLength = FDCAN_DLC_BYTES_8;
    Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    Header.BitRateSwitch = fd_brs ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    Header.FDFormat = fd_brs ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    return HAL_FDCAN_AddMessageToTxFifoQ(bus, &Header, data.data()) == HAL_OK;
}
} // namespace motor_can
