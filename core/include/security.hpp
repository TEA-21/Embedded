#pragma once

#include "neighbor_table.hpp"
#include "packet.hpp"
#include "v2v_config.hpp"

#include <cstdint>

namespace v2v {

int32_t gnss_delta_ms(uint32_t a_ms, uint32_t b_ms);
bool check_freshness(uint32_t now_ms, uint32_t pkt_ts_ms);
bool check_verified_replay(const NeighborEntry& entry, uint16_t seq_num);
void update_verified_replay(NeighborEntry& entry, uint16_t seq_num);

bool check_physics_plausibility(const V2VPacket& pkt, const NeighborEntry* prior, const V2VConfig& cfg);
bool check_scalar_plausibility(const V2VPacket& pkt, const NeighborEntry* prior, const V2VConfig& cfg);

class NegativeCryptoCache {
public:
    static constexpr int kCapacity = 16;
    static constexpr int32_t kTtlMs = 200;

    void reset();
    bool contains(const V2VPacket& pkt, uint32_t now_ms) const;
    void insert(const V2VPacket& pkt, uint32_t now_ms);

private:
    struct Slot {
        bool valid;
        uint32_t pseudonym_id;
        uint16_t seq_num;
        uint8_t cert_hash[6];
        uint8_t sig_prefix[8];
        uint32_t rx_ms;
    };
    Slot slots_[kCapacity]{};
    int head_ = 0;
};

class PseudonymManager {
public:
    void init(uint32_t initial_id, uint32_t now_ms);
    uint32_t current_id() const { return current_id_; }
    uint16_t next_seq() { return seq_num_++; }
    const uint8_t* cert_hash() const { return cert_hash_; }
    void maybe_rotate(uint32_t new_id, uint32_t now_ms, bool active_threat);

private:
    uint32_t current_id_ = 0;
    uint16_t seq_num_ = 0;
    uint32_t last_rotate_ms_ = 0;
    uint8_t cert_hash_[6]{};
};

} // namespace v2v
