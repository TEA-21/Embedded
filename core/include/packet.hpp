#pragma once

#include <cstddef>
#include <cstdint>

namespace v2v {

constexpr uint8_t kProtocolVersion = 1;
constexpr uint8_t kFlagModeScalar = 0x10;
constexpr uint8_t kFlagTtlRelay = 0x20;
constexpr uint8_t kStatusGnssSpoof = 0x01;

#pragma pack(push, 1)
struct V2VPacket {
    uint8_t version_flags;
    uint32_t pseudonym_id;
    uint16_t seq_num;
    uint32_t timestamp_ms;
    int32_t lat_e7;
    int32_t lon_e7;
    int32_t alt_cm;
    int16_t vx_cms;
    int16_t vy_cms;
    int16_t vz_cms;
    int16_t yaw_rate_mrads;
    int16_t accel_cms2;
    uint16_t hdop_cm;
    uint16_t dim_dm;
    uint8_t status_flags;
    uint8_t signature[64];
    uint8_t cert_hash[6];
};
#pragma pack(pop)

static_assert(sizeof(V2VPacket) == 108, "V2VPacket must be exactly 108 bytes");
static_assert(offsetof(V2VPacket, version_flags) == 0, "offset 0");
static_assert(offsetof(V2VPacket, pseudonym_id) == 1, "offset 1");
static_assert(offsetof(V2VPacket, seq_num) == 5, "offset 5");
static_assert(offsetof(V2VPacket, timestamp_ms) == 7, "offset 7");
static_assert(offsetof(V2VPacket, lat_e7) == 11, "offset 11");
static_assert(offsetof(V2VPacket, lon_e7) == 15, "offset 15");
static_assert(offsetof(V2VPacket, alt_cm) == 19, "offset 19");
static_assert(offsetof(V2VPacket, vx_cms) == 23, "offset 23");
static_assert(offsetof(V2VPacket, vy_cms) == 25, "offset 25");
static_assert(offsetof(V2VPacket, vz_cms) == 27, "offset 27");
static_assert(offsetof(V2VPacket, yaw_rate_mrads) == 29, "offset 29");
static_assert(offsetof(V2VPacket, accel_cms2) == 31, "offset 31");
static_assert(offsetof(V2VPacket, hdop_cm) == 33, "offset 33");
static_assert(offsetof(V2VPacket, dim_dm) == 35, "offset 35");
static_assert(offsetof(V2VPacket, status_flags) == 37, "offset 37");
static_assert(offsetof(V2VPacket, signature) == 38, "offset 38");
static_assert(offsetof(V2VPacket, cert_hash) == 102, "offset 102");

inline uint8_t pack_version_flags(uint8_t version, bool scalar_mode, bool ttl_relay) {
    uint8_t vf = static_cast<uint8_t>(version & 0x0F);
    if (scalar_mode) {
        vf |= kFlagModeScalar;
    }
    if (ttl_relay) {
        vf |= kFlagTtlRelay;
    }
    return vf;
}

inline uint8_t pkt_version(uint8_t vf) {
    return static_cast<uint8_t>(vf & 0x0F);
}

inline bool pkt_is_scalar(uint8_t vf) {
    return (vf & kFlagModeScalar) != 0;
}

inline bool pkt_has_ttl(uint8_t vf) {
    return (vf & kFlagTtlRelay) != 0;
}

inline uint16_t pack_dim_dm(uint8_t length_dm, uint8_t width_dm) {
    return static_cast<uint16_t>(length_dm) | (static_cast<uint16_t>(width_dm) << 8);
}

inline uint8_t unpack_length_dm(uint16_t dim_dm) {
    return static_cast<uint8_t>(dim_dm & 0xFF);
}

inline uint8_t unpack_width_dm(uint16_t dim_dm) {
    return static_cast<uint8_t>((dim_dm >> 8) & 0xFF);
}

void build_signed_slice(const V2VPacket& pkt, uint8_t out[38]);
uint32_t fnv1a_32(const uint8_t* data, size_t len);

} // namespace v2v
