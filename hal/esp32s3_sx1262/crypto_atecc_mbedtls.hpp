#pragma once

#include "driver/i2c_master.h"
#include "packet.hpp"

#include <cstdint>

namespace v2v_esp32 {

enum class CryptoBackend : uint8_t {
    MbedTls = 0,
    Atecc608c = 1,
};

// Dual-backend ECDSA P-256 signer/verifier over canonical TTL-masked bytes [0..37].
class CryptoAteccMbedtls {
public:
    bool init(CryptoBackend backend, i2c_master_dev_handle_t atecc_dev = nullptr);
    bool sign_packet(uint32_t pseudonym_id, v2v::V2VPacket* pkt);
    bool verify_packet(const v2v::V2VPacket* pkt);
    CryptoBackend backend() const { return backend_; }

private:
    bool hash_canonical_slice(const v2v::V2VPacket& pkt, uint8_t digest[32]);

    CryptoBackend backend_ = CryptoBackend::MbedTls;
    i2c_master_dev_handle_t atecc_dev_ = nullptr;
};

} // namespace v2v_esp32
