#include "sal.hpp"

#include <cstring>

namespace v2v {

void ScalarUwbCache::reset() {
    std::memset(slots_, 0, sizeof(slots_));
}

void ScalarUwbCache::upsert(const ScalarUwbSample& sample) {
    int free_idx = -1;
    int oldest_idx = 0;
    for (int i = 0; i < kMaxSlots; ++i) {
        if (slots_[i].occupied && slots_[i].sample.peer_id == sample.peer_id) {
            slots_[i].sample = sample;
            return;
        }
        if (!slots_[i].occupied && free_idx < 0) {
            free_idx = i;
        }
        if (slots_[i].occupied &&
            static_cast<int32_t>(slots_[i].sample.timestamp_ms - slots_[oldest_idx].sample.timestamp_ms) < 0) {
            oldest_idx = i;
        }
    }
    int target = (free_idx >= 0) ? free_idx : oldest_idx;
    slots_[target].occupied = true;
    slots_[target].sample = sample;
}

bool ScalarUwbCache::find_fresh(uint32_t peer_id, uint32_t now_ms, ScalarUwbSample* out) const {
    for (int i = 0; i < kMaxSlots; ++i) {
        if (slots_[i].occupied && slots_[i].sample.peer_id == peer_id) {
            int32_t age = static_cast<int32_t>(now_ms - slots_[i].sample.timestamp_ms);
            if (age <= 1500 && age >= -500) {
                if (out) {
                    *out = slots_[i].sample;
                }
                return true;
            }
        }
    }
    return false;
}

} // namespace v2v
