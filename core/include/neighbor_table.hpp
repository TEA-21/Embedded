#pragma once

#include <cstdint>

namespace v2v {

struct NeighborEntry {
    bool occupied;
    uint32_t pseudonym_id;
    uint32_t last_seen_ms;
    float distance_m;
    float d_thresh_m;

    bool verified_valid;
    uint32_t verified_seen_ms;
    uint32_t verified_pkt_ts_ms;
    uint16_t verified_seq_num;
    uint64_t verified_replay_mask_64;
    int32_t verified_lat_e7;
    int32_t verified_lon_e7;
    int32_t verified_alt_cm;
    float verified_vx_mps;
    float verified_vy_mps;
    float verified_vz_mps;

    bool soft_valid;
    uint32_t soft_seen_ms;
};

class NeighborTable {
public:
    static constexpr int kMaxEntries = 32;
    static constexpr int32_t kTtlMs = 1500;

    void reset();
    void evict_expired(uint32_t now_ms);
    NeighborEntry* find(uint32_t pseudonym_id, uint32_t now_ms);
    const NeighborEntry* find_const(uint32_t pseudonym_id) const;
    NeighborEntry* upsert_or_alloc(uint32_t pseudonym_id, uint32_t now_ms);
    void evict_if_unverified(uint32_t pseudonym_id);
    int active_count(uint32_t now_ms);

    const NeighborEntry* entries() const { return entries_; }

private:
    NeighborEntry entries_[kMaxEntries]{};
};

class ExactFrameRing {
public:
    static constexpr int kCapacity = 128;
    static constexpr int32_t kDupWindowMs = 500;

    void reset();
    bool is_duplicate(uint32_t pseudonym_id, uint16_t seq_num, uint32_t hash32, uint32_t now_ms) const;
    void record(uint32_t pseudonym_id, uint16_t seq_num, uint32_t hash32, uint32_t now_ms);

private:
    struct Slot {
        bool valid;
        uint32_t pseudonym_id;
        uint16_t seq_num;
        uint32_t hash32;
        uint32_t rx_ms;
    };
    Slot slots_[kCapacity]{};
    int head_ = 0;
};

class TtlRelayRing {
public:
    static constexpr int kCapacity = 16;

    void reset();
    bool seen(uint32_t pseudonym_id, uint16_t seq_num) const;
    void record(uint32_t pseudonym_id, uint16_t seq_num);

private:
    struct Slot {
        bool valid;
        uint32_t pseudonym_id;
        uint16_t seq_num;
    };
    Slot slots_[kCapacity]{};
    int head_ = 0;
};

} // namespace v2v
