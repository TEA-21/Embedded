#pragma once

#include <cstdint>

namespace v2v {

struct V2VPacket;

enum class AlertLevel : uint8_t {
    None = 0,
    Advisory = 1,
    Warning = 2,
    Critical = 3,
};

struct V2VHalOps {
    void* user_ctx;
    uint32_t (*now_ms)(void* ctx);
    uint64_t (*now_us)(void* ctx);
    bool (*radio_tx)(void* ctx, const uint8_t* data, uint16_t len, int8_t tx_power_dbm);
    bool (*crypto_verify_ecdsa)(void* ctx, const V2VPacket* pkt);
    bool (*crypto_sign_ecdsa)(void* ctx, V2VPacket* pkt, uint32_t pseudonym_id);
    void (*alert_trigger)(void* ctx, AlertLevel level, uint32_t peer_id, float tcpa_s, float dcpa_m);
};

} // namespace v2v
