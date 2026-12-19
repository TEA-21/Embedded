#include "neighbor_table.hpp"

#include <cstring>

namespace v2v {

void NeighborTable::reset() {
    std::memset(entries_, 0, sizeof(entries_));
}

void NeighborTable::evict_expired(uint32_t now_ms) {
    for (int i = 0; i < kMaxEntries; ++i) {
        if (!entries_[i].occupied) {
            continue;
        }
        int32_t age = static_cast<int32_t>(now_ms - entries_[i].last_seen_ms);
        if (age > kTtlMs || entries_[i].distance_m > entries_[i].d_thresh_m) {
            std::memset(&entries_[i], 0, sizeof(NeighborEntry));
        }
    }
}

NeighborEntry* NeighborTable::find(uint32_t pseudonym_id, uint32_t now_ms) {
    evict_expired(now_ms);
    for (int i = 0; i < kMaxEntries; ++i) {
        if (entries_[i].occupied && entries_[i].pseudonym_id == pseudonym_id) {
            return &entries_[i];
        }
    }
    return nullptr;
}

const NeighborEntry* NeighborTable::find_const(uint32_t pseudonym_id) const {
    for (int i = 0; i < kMaxEntries; ++i) {
        if (entries_[i].occupied && entries_[i].pseudonym_id == pseudonym_id) {
            return &entries_[i];
        }
    }
    return nullptr;
}

NeighborEntry* NeighborTable::upsert_or_alloc(uint32_t pseudonym_id, uint32_t now_ms) {
    evict_expired(now_ms);
    int free_idx = -1;
    int oldest_unverified_idx = -1;
    int farthest_idx = 0;

    for (int i = 0; i < kMaxEntries; ++i) {
        if (entries_[i].occupied) {
            if (entries_[i].pseudonym_id == pseudonym_id) {
                return &entries_[i];
            }
            if (!entries_[i].verified_valid) {
                if (oldest_unverified_idx < 0 ||
                    static_cast<int32_t>(entries_[i].last_seen_ms - entries_[oldest_unverified_idx].last_seen_ms) < 0) {
                    oldest_unverified_idx = i;
                }
            }
            if (entries_[i].distance_m > entries_[farthest_idx].distance_m) {
                farthest_idx = i;
            }
        } else if (free_idx < 0) {
            free_idx = i;
        }
    }

    int target = (free_idx >= 0) ? free_idx : ((oldest_unverified_idx >= 0) ? oldest_unverified_idx : farthest_idx);
    std::memset(&entries_[target], 0, sizeof(NeighborEntry));
    entries_[target].occupied = true;
    entries_[target].pseudonym_id = pseudonym_id;
    entries_[target].last_seen_ms = now_ms;
    return &entries_[target];
}

void NeighborTable::evict_if_unverified(uint32_t pseudonym_id) {
    for (int i = 0; i < kMaxEntries; ++i) {
        if (entries_[i].occupied && entries_[i].pseudonym_id == pseudonym_id) {
            if (!entries_[i].verified_valid) {
                std::memset(&entries_[i], 0, sizeof(NeighborEntry));
            }
            return;
        }
    }
}

int NeighborTable::active_count(uint32_t now_ms) {
    evict_expired(now_ms);
    int count = 0;
    for (int i = 0; i < kMaxEntries; ++i) {
        if (entries_[i].occupied) {
            ++count;
        }
    }
    return count;
}

void ExactFrameRing::reset() {
    std::memset(slots_, 0, sizeof(slots_));
    head_ = 0;
}

bool ExactFrameRing::is_duplicate(uint32_t pseudonym_id, uint16_t seq_num, uint32_t hash32, uint32_t now_ms) const {
    for (int i = 0; i < kCapacity; ++i) {
        if (slots_[i].valid &&
            slots_[i].pseudonym_id == pseudonym_id &&
            slots_[i].seq_num == seq_num &&
            slots_[i].hash32 == hash32) {
            int32_t age = static_cast<int32_t>(now_ms - slots_[i].rx_ms);
            if (age >= 0 && age <= kDupWindowMs) {
                return true;
            }
        }
    }
    return false;
}

void ExactFrameRing::record(uint32_t pseudonym_id, uint16_t seq_num, uint32_t hash32, uint32_t now_ms) {
    slots_[head_].valid = true;
    slots_[head_].pseudonym_id = pseudonym_id;
    slots_[head_].seq_num = seq_num;
    slots_[head_].hash32 = hash32;
    slots_[head_].rx_ms = now_ms;
    head_ = (head_ + 1) % kCapacity;
}

void TtlRelayRing::reset() {
    std::memset(slots_, 0, sizeof(slots_));
    head_ = 0;
}

bool TtlRelayRing::seen(uint32_t pseudonym_id, uint16_t seq_num) const {
    for (int i = 0; i < kCapacity; ++i) {
        if (slots_[i].valid &&
            slots_[i].pseudonym_id == pseudonym_id &&
            slots_[i].seq_num == seq_num) {
            return true;
        }
    }
    return false;
}

void TtlRelayRing::record(uint32_t pseudonym_id, uint16_t seq_num) {
    slots_[head_].valid = true;
    slots_[head_].pseudonym_id = pseudonym_id;
    slots_[head_].seq_num = seq_num;
    head_ = (head_ + 1) % kCapacity;
}

} // namespace v2v
