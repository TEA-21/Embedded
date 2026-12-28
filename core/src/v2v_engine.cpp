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

V2VPacket V2VEngine::build_unsigned_tx_packet(uint32_t now_ms) {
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
    return pkt;
}

bool V2VEngine::prepare_tx_frame(uint32_t now_ms, TxPreparedFrame* out) {
    if (!out) {
        return false;
    }
    neighbors_.evict_expired(now_ms);
    if (active_threat_ && static_cast<int32_t>(now_ms - last_threat_ms_) > 1500) {
        active_threat_ = false;
    }

    const HostKinematicState& st = ekf_.state();
    if (st.valid) {
        float speed = std::hypot(st.vx_mps, st.vy_mps);
        uint32_t interval_ms = congestion_.desired_tx_interval_ms(
            speed, st.yaw_rate_rads, active_threat_, now_ms, cfg_);
        if (!has_tx_ || static_cast<uint32_t>(now_ms - last_tx_ms_) >= interval_ms) {
            out->pkt = build_unsigned_tx_packet(now_ms);
            out->tx_power_dbm = congestion_.tx_power_dbm(now_ms, cfg_);
            out->is_relay = false;
            out->needs_sign = true;
            return true;
        }
    }

    if (relay_queue_.count > 0 &&
        (relay_queue_.last_relay_ms == 0U ||
         static_cast<uint32_t>(now_ms - relay_queue_.last_relay_ms) >= 200U)) {
        if (relay_queue_.peek(&out->pkt)) {
            out->tx_power_dbm = congestion_.tx_power_dbm(now_ms, cfg_);
            out->is_relay = true;
            out->needs_sign = false;
            return true;
        }
    }
    return false;
}

void V2VEngine::commit_tx_sent(uint32_t now_ms, bool is_relay) {
    congestion_.record_airtime(now_ms);
    if (!is_relay) {
        last_tx_ms_ = now_ms;
        has_tx_ = true;
    } else {
        V2VPacket discarded{};
        (void)relay_queue_.pop(&discarded);
        relay_queue_.last_relay_ms = now_ms;
    }
}

int32_t V2VEngine::poll_tx(uint32_t now_ms, bool* out_is_relay, int max_frames) {
    int32_t sent = 0;
    while (sent < max_frames) {
        TxPreparedFrame tx_frame{};
        if (!prepare_tx_frame(now_ms, &tx_frame)) {
            break;
        }
        if (tx_frame.needs_sign && hal_.crypto_sign_ecdsa) {
            if (!hal_.crypto_sign_ecdsa(hal_.user_ctx, &tx_frame.pkt, tx_frame.pkt.pseudonym_id)) {
                break;
            }
        }
        if (!hal_.radio_tx ||
            !hal_.radio_tx(hal_.user_ctx, reinterpret_cast<const uint8_t*>(&tx_frame.pkt),
                           sizeof(tx_frame.pkt), tx_frame.tx_power_dbm)) {
            break;
        }
        commit_tx_sent(now_ms, tx_frame.is_relay);
        if (out_is_relay) {
            out_is_relay[sent] = tx_frame.is_relay;
        }
        ++sent;
    }
    return sent;
}

RxHotpathCandidate V2VEngine::evaluate_rx_hotpath(const V2VPacket& pkt, uint32_t now_ms) {
    RxHotpathCandidate cand = ::v2v::evaluate_rx_hotpath(
        pkt, now_ms, pseudo_.current_id(), ekf_.state(), uwb_cache_,
        cfg_, hal_, neighbors_, exact_ring_, relay_ring_, neg_cache_, congestion_);

    last_steps1_7_ns_ = cand.immediate_result.steps1_7_ns;
    if (cand.immediate_result.steps1_7_ns > max_steps1_7_ns_) {
        max_steps1_7_ns_ = cand.immediate_result.steps1_7_ns;
    }
    if (!cand.needs_verify) {
        last_total_rx_ns_ = cand.immediate_result.total_rx_ns;
    }
    return cand;
}

RxAlertResult V2VEngine::finalize_rx_verified(const RxHotpathCandidate& cand, bool sig_ok, uint32_t now_ms) {
    RxAlertResult res = ::v2v::finalize_rx_verified(
        cand, sig_ok, now_ms, cfg_, hal_, neighbors_, exact_ring_,
        relay_ring_, neg_cache_, relay_queue_);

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

RxAlertResult V2VEngine::on_rx(const V2VPacket& pkt, uint32_t now_ms) {
    RxHotpathCandidate cand = evaluate_rx_hotpath(pkt, now_ms);
    if (!cand.needs_verify) {
        return cand.immediate_result;
    }
    bool sig_ok = hal_.crypto_verify_ecdsa ? hal_.crypto_verify_ecdsa(hal_.user_ctx, &cand.pkt) : false;
    return finalize_rx_verified(cand, sig_ok, now_ms);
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
