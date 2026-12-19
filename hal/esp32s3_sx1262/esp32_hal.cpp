#include "esp32_hal.hpp"
#include "esp_timer.h"

namespace v2v_esp32 {

namespace {

uint32_t esp_now_ms(void* ctx) {
    (void)ctx;
    return static_cast<uint32_t>(esp_timer_get_time() / 1000LL);
}

uint64_t esp_now_us(void* ctx) {
    (void)ctx;
    return static_cast<uint64_t>(esp_timer_get_time());
}

bool esp_radio_tx(void* ctx, const uint8_t* data, uint16_t len, int8_t tx_power_dbm) {
    auto* c = static_cast<Esp32HalContext*>(ctx);
    return c->radio.transmit_frame(data, len, tx_power_dbm);
}

bool esp_crypto_verify(void* ctx, const v2v::V2VPacket* pkt) {
    auto* c = static_cast<Esp32HalContext*>(ctx);
    return c->crypto.verify_packet(pkt);
}

bool esp_crypto_sign(void* ctx, v2v::V2VPacket* pkt, uint32_t pseudonym_id) {
    auto* c = static_cast<Esp32HalContext*>(ctx);
    return c->crypto.sign_packet(pseudonym_id, pkt);
}

void esp_alert_trigger(void* ctx, v2v::AlertLevel level, uint32_t peer_id, float tcpa_s, float dcpa_m) {
    auto* c = static_cast<Esp32HalContext*>(ctx);
    ++c->alert_count;
    c->last_alert_level = level;
    c->last_alert_peer = peer_id;
    c->last_alert_tcpa = tcpa_s;
    c->last_alert_dcpa = dcpa_m;
}

} // namespace

void esp32_hal_bind(Esp32HalContext* ctx, v2v::V2VHalOps* out_ops) {
    out_ops->user_ctx = ctx;
    out_ops->now_ms = &esp_now_ms;
    out_ops->now_us = &esp_now_us;
    out_ops->radio_tx = &esp_radio_tx;
    out_ops->crypto_verify_ecdsa = &esp_crypto_verify;
    out_ops->crypto_sign_ecdsa = &esp_crypto_sign;
    out_ops->alert_trigger = &esp_alert_trigger;
}

} // namespace v2v_esp32
