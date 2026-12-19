#include "security.hpp"
#include "ekf.hpp"

#include <cmath>
#include <cstring>

namespace v2v {

namespace {
constexpr int32_t kGnssWeekMs = 604800000;
constexpr int32_t kHalfWeekMs = kGnssWeekMs / 2;
} // namespace

int32_t gnss_delta_ms(uint32_t a_ms, uint32_t b_ms) {
    int32_t d = static_cast<int32_t>(a_ms - b_ms);
    if (d > kHalfWeekMs) {
        d -= kGnssWeekMs;
    } else if (d < -kHalfWeekMs) {
        d += kGnssWeekMs;
    }
    return d;
}

bool check_freshness(uint32_t now_ms, uint32_t pkt_ts_ms) {
    int32_t dt = gnss_delta_ms(now_ms, pkt_ts_ms);
    return dt >= -500 && dt <= 500;
}

bool check_verified_replay(const NeighborEntry& entry, uint16_t seq_num) {
    int16_t delta = static_cast<int16_t>(seq_num - entry.verified_seq_num);
    if (delta > 0) {
        return true;
    }
    if (delta <= -64) {
        return false;
    }
    uint64_t bit = 1ULL << static_cast<uint32_t>(-delta);
    return (entry.verified_replay_mask_64 & bit) == 0ULL;
}

void update_verified_replay(NeighborEntry& entry, uint16_t seq_num) {
    int16_t delta = static_cast<int16_t>(seq_num - entry.verified_seq_num);
    if (delta > 0) {
        if (delta >= 64) {
            entry.verified_replay_mask_64 = 1ULL;
        } else {
            entry.verified_replay_mask_64 = (entry.verified_replay_mask_64 << delta) | 1ULL;
        }
        entry.verified_seq_num = seq_num;
    } else if (delta > -64) {
        entry.verified_replay_mask_64 |= (1ULL << static_cast<uint32_t>(-delta));
    }
}

bool check_physics_plausibility(const V2VPacket& pkt, const NeighborEntry* prior, const V2VConfig& cfg) {
    if ((pkt.status_flags & kStatusGnssSpoof) != 0) {
        return false;
    }
    float vx = static_cast<float>(pkt.vx_cms) * 0.01f;
    float vy = static_cast<float>(pkt.vy_cms) * 0.01f;
    float vz = static_cast<float>(pkt.vz_cms) * 0.01f;
    float speed = std::sqrt(vx * vx + vy * vy + vz * vz);
    if (speed > cfg.v_max_mps) {
        return false;
    }

    if (prior != nullptr && prior->verified_valid) {
        int32_t dt_ms = gnss_delta_ms(pkt.timestamp_ms, prior->verified_pkt_ts_ms);
        int16_t seq_delta = static_cast<int16_t>(pkt.seq_num - prior->verified_seq_num);
        if (seq_delta > 0 && dt_ms <= 0) {
            return false;
        }

        double cos_lat = std::cos(static_cast<double>(prior->verified_lat_e7) * 1e-7 * kDegToRad);
        float dx = static_cast<float>(
            (static_cast<double>(pkt.lon_e7 - prior->verified_lon_e7) * 1e-7 * kDegToRad) * cos_lat * kEarthRadiusM);
        float dy = static_cast<float>(
            (static_cast<double>(pkt.lat_e7 - prior->verified_lat_e7) * 1e-7 * kDegToRad) * kEarthRadiusM);
        float dz = static_cast<float>(pkt.alt_cm - prior->verified_alt_cm) * 0.01f;

        float dvx = vx - prior->verified_vx_mps;
        float dvy = vy - prior->verified_vy_mps;
        float dvz = vz - prior->verified_vz_mps;
        float dv = std::sqrt(dvx * dvx + dvy * dvy + dvz * dvz);
        float dp = std::sqrt(dx * dx + dy * dy + dz * dz);

        if (dt_ms >= -10 && dt_ms <= 10) {
            if (dp > cfg.pos_tol_m || dv > cfg.a_max_mps2 * 0.01f + 1.0f) {
                return false;
            }
        } else {
            float dt_s = static_cast<float>(dt_ms) * 1e-3f;
            float abs_dt = std::fabs(dt_s);
            if ((dv / abs_dt) > cfg.a_max_mps2) {
                return false;
            }
            float ex = dx - prior->verified_vx_mps * dt_s;
            float ey = dy - prior->verified_vy_mps * dt_s;
            float ez = dz - prior->verified_vz_mps * dt_s;
            float pred_err = std::sqrt(ex * ex + ey * ey + ez * ez);
            if (pred_err > cfg.pos_tol_m + 0.5f * cfg.a_max_mps2 * dt_s * dt_s) {
                return false;
            }
        }
    }
    return true;
}

bool check_scalar_plausibility(const V2VPacket& pkt, const NeighborEntry* prior, const V2VConfig& cfg) {
    if ((pkt.status_flags & kStatusGnssSpoof) != 0) {
        return false;
    }
    float v = std::fabs(static_cast<float>(pkt.vx_cms) * 0.01f);
    if (v > cfg.v_max_mps) {
        return false;
    }
    if (prior != nullptr && prior->verified_valid) {
        int32_t dt_ms = gnss_delta_ms(pkt.timestamp_ms, prior->verified_pkt_ts_ms);
        int16_t seq_delta = static_cast<int16_t>(pkt.seq_num - prior->verified_seq_num);
        if (seq_delta > 0 && dt_ms <= 0) {
            return false;
        }
        float dv = std::fabs(static_cast<float>(pkt.vx_cms) * 0.01f - prior->verified_vx_mps);
        float dz = std::fabs(static_cast<float>(pkt.alt_cm - prior->verified_alt_cm) * 0.01f);
        if (dt_ms >= -10 && dt_ms <= 10) {
            if (dz > cfg.pos_tol_m || dv > cfg.a_max_mps2 * 0.01f + 1.0f) {
                return false;
            }
        } else {
            float abs_dt = std::fabs(static_cast<float>(dt_ms) * 1e-3f);
            if ((dv / abs_dt) > cfg.a_max_mps2 || dz > cfg.pos_tol_m + cfg.v_max_mps * abs_dt) {
                return false;
            }
        }
    }
    return true;
}

void NegativeCryptoCache::reset() {
    std::memset(slots_, 0, sizeof(slots_));
    head_ = 0;
}

bool NegativeCryptoCache::contains(const V2VPacket& pkt, uint32_t now_ms) const {
    for (int i = 0; i < kCapacity; ++i) {
        if (!slots_[i].valid) {
            continue;
        }
        int32_t age = static_cast<int32_t>(now_ms - slots_[i].rx_ms);
        if (age < 0 || age > kTtlMs) {
            continue;
        }
        if (slots_[i].pseudonym_id == pkt.pseudonym_id &&
            slots_[i].seq_num == pkt.seq_num &&
            std::memcmp(slots_[i].cert_hash, pkt.cert_hash, 6) == 0 &&
            std::memcmp(slots_[i].sig_prefix, pkt.signature, 8) == 0) {
            return true;
        }
    }
    return false;
}

void NegativeCryptoCache::insert(const V2VPacket& pkt, uint32_t now_ms) {
    slots_[head_].valid = true;
    slots_[head_].pseudonym_id = pkt.pseudonym_id;
    slots_[head_].seq_num = pkt.seq_num;
    std::memcpy(slots_[head_].cert_hash, pkt.cert_hash, 6);
    std::memcpy(slots_[head_].sig_prefix, pkt.signature, 8);
    slots_[head_].rx_ms = now_ms;
    head_ = (head_ + 1) % kCapacity;
}

void PseudonymManager::init(uint32_t initial_id, uint32_t now_ms) {
    current_id_ = initial_id;
    seq_num_ = 0;
    last_rotate_ms_ = now_ms;
    for (int i = 0; i < 6; ++i) {
        cert_hash_[i] = static_cast<uint8_t>((initial_id >> ((i % 4) * 8)) ^ (0xA5 + i * 17));
    }
}

void PseudonymManager::maybe_rotate(uint32_t new_id, uint32_t now_ms, bool active_threat) {
    if (active_threat) {
        return;
    }
    current_id_ = new_id;
    seq_num_ = 0;
    last_rotate_ms_ = now_ms;
    for (int i = 0; i < 6; ++i) {
        cert_hash_[i] = static_cast<uint8_t>((new_id >> ((i % 4) * 8)) ^ (0xA5 + i * 17));
    }
}

} // namespace v2v
