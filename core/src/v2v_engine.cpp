#include "v2v_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace v2v {

namespace {

template <typename T>
T clamp_i16(double val) {
    long long r = std::llround(val);
    if (r > 32767LL) {
        return static_cast<T>(32767);
    }
    if (r < -32768LL) {
        return static_cast<T>(-32768);
    }
    return static_cast<T>(r);
}

} // namespace

void V2VEngine::init(uint32_t pseudonym_id, const V2VConfig& cfg, const V2VHalOps& hal) {
    cfg_ = cfg;
    hal_ = hal;
    ekf_.reset();
    uwb_cache_.reset();
    neighbors_.reset();
    exact_ring_.reset();
    relay_ring_.reset();
    neg_cache_.reset();
    pseudo_.init(pseudonym_id, hal.now_ms ? hal.now_ms(hal.user_ctx) : 0U);
    congestion_.reset();
    relay_queue_.reset();
    last_tx_ms_ = 0;
    has_tx_ = false;
    active_threat_ = false;
    last_threat_ms_ = 0;
    last_steps1_7_ns_ = 0;
    max_steps1_7_ns_ = 0;
    last_total_rx_ns_ = 0;
    ecdsa_calls_ = 0;
    alerts_count_ = 0;
}

void V2VEngine::set_config(const V2VConfig& cfg) {
    cfg_ = cfg;
}

void V2VEngine::step_sensors(const VectorSample& sample) {
    ekf_.step(sample, cfg_);
}

void V2VEngine::step_uwb(const ScalarUwbSample& sample) {
    uwb_cache_.upsert(sample);
}

V2VPacket V2VEngine::build_tx_packet(uint32_t now_ms) {
    V2VPacket pkt{};
    const HostKinematicState& st = ekf_.state();
    bool scalar = (st.mode == SensorMode::ScalarUWB);
    bool ttl = (cfg_.enable_ttl_relay != 0);
    pkt.version_flags = pack_version_flags(kProtocolVersion, scalar, ttl);
    pkt.pseudonym_id = pseudo_.current_id();
    pkt.seq_num = pseudo_.next_seq();
    pkt.timestamp_ms = now_ms;

    if (st.valid && !scalar) {
        double cos_lat0 = std::cos(static_cast<double>(st.lat0_e7) * 1e-7 * kDegToRad);
        cos_lat0 = std::max(0.01, cos_lat0);
        pkt.lat_e7 = st.lat0_e7 + static_cast<int32_t>(
            std::llround((static_cast<double>(st.py_m) / kEarthRadiusM) * kRadToDeg * 1e7));
        pkt.lon_e7 = st.lon0_e7 + static_cast<int32_t>(
            std::llround((static_cast<double>(st.px_m) / (kEarthRadiusM * cos_lat0)) * kRadToDeg * 1e7));
        pkt.alt_cm = st.alt0_cm + static_cast<int32_t>(std::llround(static_cast<double>(st.pz_m) * 100.0));
    } else if (st.valid && scalar) {
        pkt.lat_e7 = 0;
        pkt.lon_e7 = 0;
        pkt.alt_cm = st.alt0_cm + static_cast<int32_t>(std::llround(static_cast<double>(st.pz_m) * 100.0));
    }

    pkt.vx_cms = clamp_i16<int16_t>(static_cast<double>(st.vx_mps) * 100.0);
    pkt.vy_cms = scalar ? 0 : clamp_i16<int16_t>(static_cast<double>(st.vy_mps) * 100.0);
    pkt.vz_cms = clamp_i16<int16_t>(static_cast<double>(st.vz_mps) * 100.0);
    pkt.yaw_rate_mrads = clamp_i16<int16_t>(static_cast<double>(st.yaw_rate_rads) * 1000.0);
    pkt.accel_cms2 = clamp_i16<int16_t>(static_cast<double>(st.accel_long_mps2) * 100.0);
    pkt.hdop_cm = st.fused_hdop_cm;
    pkt.dim_dm = pack_dim_dm(cfg_.length_dm, cfg_.width_dm);
    pkt.status_flags = st.status_flags;
    std::memcpy(pkt.cert_hash, pseudo_.cert_hash(), 6);

    if (hal_.crypto_sign_ecdsa) {
        hal_.crypto_sign_ecdsa(hal_.user_ctx, &pkt, pkt.pseudonym_id);
    }
    return pkt;
}

int32_t V2VEngine::poll_tx(uint32_t now_ms, bool* out_is_relay, int max_frames) {
    neighbors_.evict_expired(now_ms);
    if (active_threat_ && static_cast<int32_t>(now_ms - last_threat_ms_) > 1500) {
        active_threat_ = false;
    }

    int32_t sent = 0;
    const HostKinematicState& st = ekf_.state();
    if (st.valid && sent < max_frames) {
        float speed = std::hypot(st.vx_mps, st.vy_mps);
        uint32_t interval_ms = congestion_.desired_tx_interval_ms(
            speed, st.yaw_rate_rads, active_threat_, now_ms, cfg_);
        if (!has_tx_ || static_cast<uint32_t>(now_ms - last_tx_ms_) >= interval_ms) {
            V2VPacket pkt = build_tx_packet(now_ms);
            int8_t pwr = congestion_.tx_power_dbm(now_ms, cfg_);
            if (hal_.radio_tx && hal_.radio_tx(hal_.user_ctx, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt), pwr)) {
                congestion_.record_airtime(now_ms);
                last_tx_ms_ = now_ms;
                has_tx_ = true;
                if (out_is_relay) {
                    out_is_relay[sent] = false;
                }
                ++sent;
            }
        }
    }

    // Drain relay queue capped at <= 5 Hz (200 ms)
    while (sent < max_frames && relay_queue_.count > 0) {
        if (relay_queue_.last_relay_ms != 0 &&
            static_cast<uint32_t>(now_ms - relay_queue_.last_relay_ms) < 200U) {
            break;
        }
        V2VPacket rpkt{};
        if (!relay_queue_.pop(&rpkt)) {
            break;
        }
        int8_t pwr = congestion_.tx_power_dbm(now_ms, cfg_);
        if (hal_.radio_tx && hal_.radio_tx(hal_.user_ctx, reinterpret_cast<const uint8_t*>(&rpkt), sizeof(rpkt), pwr)) {
            congestion_.record_airtime(now_ms);
            relay_queue_.last_relay_ms = now_ms;
            if (out_is_relay) {
                out_is_relay[sent] = true;
            }
            ++sent;
        }
    }
    return sent;
}

RxAlertResult V2VEngine::on_rx(const V2VPacket& pkt, uint32_t now_ms) {
    RxAlertResult res = process_rx_packet(
        pkt, now_ms, pseudo_.current_id(), ekf_.state(), uwb_cache_,
        cfg_, hal_, neighbors_, exact_ring_, relay_ring_, neg_cache_,
        congestion_, relay_queue_);

    last_steps1_7_ns_ = res.steps1_7_ns;
    if (res.steps1_7_ns > max_steps1_7_ns_) {
        max_steps1_7_ns_ = res.steps1_7_ns;
    }
    last_total_rx_ns_ = res.total_rx_ns;
    if (res.ecdsa_called) {
        ++ecdsa_calls_;
    }
    if (res.triggered) {
        ++alerts_count_;
        active_threat_ = true;
        last_threat_ms_ = now_ms;
    }
    return res;
}

bool V2VEngine::has_verified_peer(uint32_t peer_id, uint32_t now_ms) {
    NeighborEntry* e = neighbors_.find(peer_id, now_ms);
    return (e != nullptr && e->verified_valid);
}

void V2VEngine::rotate_pseudonym(uint32_t new_id, uint32_t now_ms) {
    pseudo_.maybe_rotate(new_id, now_ms, active_threat_);
}

EngineStats V2VEngine::stats(uint32_t now_ms) const {
    EngineStats s{};
    s.last_steps1_7_ns = last_steps1_7_ns_;
    s.max_steps1_7_ns = max_steps1_7_ns_;
    s.last_total_rx_ns = last_total_rx_ns_;
    s.ecdsa_calls = ecdsa_calls_;
    s.alerts_count = alerts_count_;
    s.cbr = congestion_.cbr(now_ms);
    s.n_active = congestion_.n_active(now_ms);
    return s;
}

} // namespace v2v
