#pragma once

#include "congestion.hpp"
#include "hal_interface.hpp"
#include "neighbor_table.hpp"
#include "packet.hpp"
#include "sal.hpp"
#include "security.hpp"
#include "v2v_config.hpp"

#include <cstdint>

namespace v2v {

struct RxAlertResult {
    bool triggered = false;
    AlertLevel level = AlertLevel::None;
    uint32_t peer_id = 0;
    float tcpa_s = 0.0f;
    float dcpa_m = 0.0f;
    uint64_t steps1_7_ns = 0;
    uint64_t total_rx_ns = 0;
    bool ecdsa_called = false;
};

struct RxHotpathCandidate {
    bool needs_verify = false;
    bool is_relay_only = false;
    bool is_scalar = false;
    V2VPacket pkt{};
    uint32_t rx_now_ms = 0;
    uint32_t frame_hash = 0;
    float dist_m = 0.0f;
    float d_thresh_m = 0.0f;
    float tcpa_s = 0.0f;
    float dcpa_m = 0.0f;
    uint64_t t0_ns = 0;
    RxAlertResult immediate_result{};
};

struct RelayQueue {
    static constexpr int kCapacity = 4;

    V2VPacket frames[kCapacity]{};
    int head = 0;
    int tail = 0;
    int count = 0;
    uint32_t last_relay_ms = 0;

    void reset();
    bool push(const V2VPacket& pkt);
    bool peek(V2VPacket* out) const;
    bool pop(V2VPacket* out);
};

RxHotpathCandidate evaluate_rx_hotpath(
    const V2VPacket& pkt,
    uint32_t now_ms,
    uint32_t self_id,
    const HostKinematicState& host,
    const ScalarUwbCache& uwb_cache,
    const V2VConfig& cfg,
    const V2VHalOps& hal,
    NeighborTable& neighbors,
    ExactFrameRing& exact_ring,
    const TtlRelayRing& relay_ring,
    const NegativeCryptoCache& neg_cache,
    CongestionController& congestion);

RxAlertResult finalize_rx_verified(
    const RxHotpathCandidate& cand,
    bool sig_ok,
    uint32_t now_ms,
    const V2VConfig& cfg,
    const V2VHalOps& hal,
    NeighborTable& neighbors,
    ExactFrameRing& exact_ring,
    TtlRelayRing& relay_ring,
    NegativeCryptoCache& neg_cache,
    RelayQueue& relay_queue);

RxAlertResult process_rx_packet(
    const V2VPacket& pkt,
    uint32_t now_ms,
    uint32_t self_id,
    const HostKinematicState& host,
    const ScalarUwbCache& uwb_cache,
    const V2VConfig& cfg,
    const V2VHalOps& hal,
    NeighborTable& neighbors,
    ExactFrameRing& exact_ring,
    TtlRelayRing& relay_ring,
    NegativeCryptoCache& neg_cache,
    CongestionController& congestion,
    RelayQueue& relay_queue);

} // namespace v2v
