#include "congestion.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace v2v {

void CongestionController::reset() {
    std::memset(airtime_, 0, sizeof(airtime_));
    airtime_head_ = 0;
    std::memset(senders_, 0, sizeof(senders_));
}

void CongestionController::record_airtime(uint32_t now_ms) {
    airtime_[airtime_head_].valid = true;
    airtime_[airtime_head_].ts_ms = now_ms;
    airtime_head_ = (airtime_head_ + 1) % kAirtimeCap;
}

void CongestionController::record_sender(uint32_t pseudonym_id, uint32_t now_ms) {
    int free_idx = -1;
    int oldest_idx = 0;
    for (int i = 0; i < kSenderCap; ++i) {
        if (senders_[i].valid) {
            int32_t age = static_cast<int32_t>(now_ms - senders_[i].last_seen_ms);
            if (age > kWindowMs || age < -kWindowMs) {
                senders_[i].valid = false;
                if (free_idx < 0) {
                    free_idx = i;
                }
                continue;
            }
            if (senders_[i].pseudonym_id == pseudonym_id) {
                senders_[i].last_seen_ms = now_ms;
                return;
            }
            if (static_cast<int32_t>(senders_[i].last_seen_ms - senders_[oldest_idx].last_seen_ms) < 0) {
                oldest_idx = i;
            }
        } else if (free_idx < 0) {
            free_idx = i;
        }
    }
    int target = (free_idx >= 0) ? free_idx : oldest_idx;
    senders_[target].valid = true;
    senders_[target].pseudonym_id = pseudonym_id;
    senders_[target].last_seen_ms = now_ms;
}

float CongestionController::cbr(uint32_t now_ms) const {
    int count = 0;
    for (int i = 0; i < kAirtimeCap; ++i) {
        if (airtime_[i].valid) {
            int32_t age = static_cast<int32_t>(now_ms - airtime_[i].ts_ms);
            if (age >= 0 && age <= kWindowMs) {
                ++count;
            }
        }
    }
    float ratio = (static_cast<float>(count) * kPacketAirtimeMs) / static_cast<float>(kWindowMs);
    return std::min(1.0f, ratio);
}

uint32_t CongestionController::n_active(uint32_t now_ms) const {
    uint32_t count = 0;
    for (int i = 0; i < kSenderCap; ++i) {
        if (senders_[i].valid) {
            int32_t age = static_cast<int32_t>(now_ms - senders_[i].last_seen_ms);
            if (age >= 0 && age <= kWindowMs) {
                ++count;
            }
        }
    }
    return count;
}

uint32_t CongestionController::desired_tx_interval_ms(float speed_mps, float yaw_rate_rads, bool active_threat,
                                                      uint32_t now_ms, const V2VConfig& cfg) const {
    uint32_t base_ms = 200; // 5 Hz default
    if (speed_mps > 15.0f || std::fabs(yaw_rate_rads) > cfg.omega_thresh_rads || active_threat) {
        base_ms = 100; // 10 Hz
    } else if (speed_mps < (5.0f / 3.6f)) {
        base_ms = 1000; // 1 Hz
    }

    float cur_cbr = cbr(now_ms);
    uint32_t n = n_active(now_ms);
    if (cur_cbr > cfg.cbr_throttle_thresh || n > cfg.n_active_power_thresh) {
        uint32_t effective_n = std::max<uint32_t>(n + 1, 1);
        float target = std::max(0.05f, cfg.cbr_target);
        uint32_t fair_ms = static_cast<uint32_t>(std::ceil((static_cast<float>(effective_n) * kPacketAirtimeMs) / target));
        if (cur_cbr > cfg.cbr_target) {
            fair_ms = std::max<uint32_t>(fair_ms, base_ms * 3);
        }
        base_ms = std::min<uint32_t>(2000, std::max(base_ms, fair_ms));
    }
    return base_ms;
}

int8_t CongestionController::tx_power_dbm(uint32_t now_ms, const V2VConfig& cfg) const {
    uint32_t n = n_active(now_ms);
    if (n <= cfg.n_active_power_thresh) {
        return 22;
    }
    if (n <= cfg.n_active_power_thresh + 6) {
        return 14;
    }
    if (n <= cfg.n_active_power_thresh + 14) {
        return 10;
    }
    if (n <= cfg.n_active_power_thresh + 26) {
        return 4;
    }
    return 0;
}

} // namespace v2v
