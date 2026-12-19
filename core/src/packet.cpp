#include "packet.hpp"

#include <cstring>

namespace v2v {

void build_signed_slice(const V2VPacket& pkt, uint8_t out[38]) {
    std::memcpy(out, &pkt, 38);
    out[0] = static_cast<uint8_t>(out[0] & ~kFlagTtlRelay);
}

uint32_t fnv1a_32(const uint8_t* data, size_t len) {
    uint32_t hash = 2166136261u;
    for (size_t i = 0; i < len; ++i) {
        hash ^= data[i];
        hash *= 16777619u;
    }
    return hash;
}

} // namespace v2v
