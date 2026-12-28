#pragma once

#include "collision.hpp"
#include "congestion.hpp"
#include "ekf.hpp"
#include "hal_interface.hpp"
#include "neighbor_table.hpp"
#include "packet.hpp"
#include "sal.hpp"
#include "security.hpp"
#include "v2v_config.hpp"

#include <cstdint>

namespace v2v {

struct TxPreparedFrame {
    V2VPacket pkt{};
    int8_t tx_power_dbm = 22;
    bool is_relay = false;
    bool needs_sign = false;
};

struct EngineStats {
    uint64_t last_steps1_7_ns = 0;
    uint64_t max_steps1_7_ns = 0;
    uint64_t last_total_rx_ns = 0;
    uint64_t ecdsa_calls = 0;
    uint64_t alerts_count = 0;
    float cbr = 0.0f;
    uint32_t n_active = 0;
};

class V2VEngine {
public:
    void init(uint32_t pseudonym_id, const V2VConfig& cfg, const V2VHalOps& hal);
    void set_config(const V2VConfig& cfg);
    const V2VConfig& config() const { return cfg_; }

    void step_sensors(const VectorSample& sample);
    void step_uwb(const ScalarUwbSample& sample);
    bool prepare_tx_frame(uint32_t now_ms, TxPreparedFrame* out);
    void commit_tx_sent(uint32_t now_ms, bool is_relay);
    int32_t poll_tx(uint32_t now_ms, bool* out_is_relay = nullptr, int max_frames = 4);
    RxHotpathCandidate evaluate_rx_hotpath(const V2VPacket& pkt, uint32_t now_ms);
    RxAlertResult finalize_rx_verified(const RxHotpathCandidate& cand, bool sig_ok, uint32_t now_ms);
    RxAlertResult on_rx(const V2VPacket& pkt, uint32_t now_ms);

    bool has_verified_peer(uint32_t peer_id, uint32_t now_ms);
    void rotate_pseudonym(uint32_t new_id, uint32_t now_ms);
    const HostKinematicState& host_state() const { return ekf_.state(); }
    const NeighborTable& neighbors() const { return neighbors_; }
    EngineStats stats(uint32_t now_ms) const;

private:
    V2VConfig cfg_{};
    V2VHalOps hal_{};
    LightweightEkf ekf_{};
    ScalarUwbCache uwb_cache_{};
    NeighborTable neighbors_{};
    ExactFrameRing exact_ring_{};
    TtlRelayRing relay_ring_{};
    NegativeCryptoCache neg_cache_{};
    PseudonymManager pseudo_{};
    CongestionController congestion_{};
    RelayQueue relay_queue_{};

    uint32_t last_tx_ms_ = 0;
    bool has_tx_ = false;
    bool active_threat_ = false;
    uint32_t last_threat_ms_ = 0;

    uint64_t last_steps1_7_ns_ = 0;
    uint64_t max_steps1_7_ns_ = 0;
    uint64_t last_total_rx_ns_ = 0;
    uint64_t ecdsa_calls_ = 0;
    uint64_t alerts_count_ = 0;

    V2VPacket build_unsigned_tx_packet(uint32_t now_ms);
};

static_assert(sizeof(V2VEngine) < 65536, "V2VEngine must fit well under 64 KB static RAM");

} // namespace v2v
