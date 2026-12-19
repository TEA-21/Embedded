#pragma once

#include "hal_interface.hpp"
#include "packet.hpp"

#include <cstdint>

namespace v2v_sim {

struct TxCaptureEntry {
    uint8_t data[108];
    int8_t tx_power_dbm;
    uint8_t is_relay;
};

struct SimHalState {
    static constexpr int kTxRingCap = 8;

    TxCaptureEntry tx_ring[kTxRingCap]{};
    int tx_count = 0;

    v2v::AlertLevel last_alert_level = v2v::AlertLevel::None;
    uint32_t last_alert_peer = 0;
    float last_alert_tcpa = 0.0f;
    float last_alert_dcpa = 0.0f;
    bool alert_fired = false;

    uint32_t sim_now_ms = 0;
    uint64_t sim_now_us = 0;
};

void sim_hal_init(SimHalState* state, v2v::V2VHalOps* out_ops);
void sim_hal_sign_packet(uint32_t pseudonym_id, v2v::V2VPacket* pkt);
bool sim_hal_verify_packet(const v2v::V2VPacket* pkt);

} // namespace v2v_sim
