#include "transmission.hpp"

namespace gimbal
{

transmission::transmission(UART_HandleTypeDef* uart)
    : transmission(uart, Config{})
{}

transmission::transmission(UART_HandleTypeDef* uart, const Config& cfg)
    : cfg_(cfg), sbus_(uart)
{}

void transmission::Loop()
{
    const uint32_t now = HAL_GetTick();
    if (now - recover_tick_ < cfg_.recover_ms) return;

    if (!sbus_.Is_Ready())
    {
        recover_tick_ = now;
        (void)sbus_.Init();
        return;
    }
    if (sbus_.Is_Stale(now))
    {
        recover_tick_ = now;
        (void)sbus_.Recover_Soft();
    }
}

RcState transmission::Read() const
{
    RcState state;
    if (!sbus_.Is_Online(cfg_.timeout_ms)) return state;
    state.online = true;

    RcSnapshot snap;
    sbus_.Get_Snapshot(snap);
    state.failsafe = snap.failsafe;
    if (state.failsafe) return state;

    const float en = snap.Normalised(cfg_.enable_ch, 0.0f);
    state.enable = cfg_.enable_high ? (en > cfg_.enable_threshold)
                                    : (en < -cfg_.enable_threshold);
    state.pitch_rate = snap.Normalised(cfg_.pitch_ch, cfg_.deadband) * cfg_.max_rate;
    state.yaw_rate = snap.Normalised(cfg_.yaw_ch, cfg_.deadband) * cfg_.max_yaw_rate;
    return state;
}

}  // namespace gimbal
