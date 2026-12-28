#pragma once

#include "v2v_config.hpp"

#include <cstdint>

namespace v2v {

class CongestionController {
public:
    static constexpr int kAirtimeCap = 256;
    static constexpr int kSenderCap = 128;
    static constexpr int32_t kWindowMs = 1000;
    static constexpr float kPacketAirtimeMs = 3.7f;

    void reset();
    void record_airtime(uint32_t now_ms);
    void record_sender(uint32_t pseudonym_id, uint32_t now_ms);
    float cbr(uint32_t now_ms) const;
    uint32_t n_active(uint32_t now_ms) const;
    uint32_t desired_tx_interval_ms(float speed_mps, float yaw_rate_rads, bool active_threat,
                                    uint32_t now_ms, const V2VConfig& cfg) const;
    int8_t tx_power_dbm(uint32_t now_ms, const V2VConfig& cfg) const;

private:
    struct AirtimeSlot {
        bool valid;
        uint32_t ts_ms;
    };
    struct SenderSlot {
        bool valid;
        uint32_t pseudonym_id;
        uint32_t last_seen_ms;
    };
    AirtimeSlot airtime_[kAirtimeCap]{};
    int airtime_head_ = 0;
    SenderSlot senders_[kSenderCap]{};
};

} // namespace v2v
