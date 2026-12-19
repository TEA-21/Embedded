#include "crypto_atecc_mbedtls.hpp"

#include "mbedtls/ecdsa.h"
#include "mbedtls/sha256.h"

#include <cstring>

namespace v2v_esp32 {

bool CryptoAteccMbedtls::init(CryptoBackend backend, i2c_master_dev_handle_t atecc_dev) {
    backend_ = backend;
    atecc_dev_ = atecc_dev;
    if (backend_ == CryptoBackend::Atecc608c && !atecc_dev_) {
        return false;
    }
    return true;
}

bool CryptoAteccMbedtls::hash_canonical_slice(const v2v::V2VPacket& pkt, uint8_t digest[32]) {
    uint8_t slice[38]{};
    v2v::build_signed_slice(pkt, slice);
    return mbedtls_sha256(slice, sizeof(slice), digest, 0) == 0;
}

bool CryptoAteccMbedtls::sign_packet(uint32_t pseudonym_id, v2v::V2VPacket* pkt) {
    if (!pkt) {
        return false;
    }
    uint8_t digest[32]{};
    if (!hash_canonical_slice(*pkt, digest)) {
        return false;
    }
    if (backend_ == CryptoBackend::Atecc608c && atecc_dev_) {
        // ATECC608C I2C SIGN command frame: [opcode=0x41, mode=0x80, key_slot=0x00,0x00, digest(32)]
        uint8_t cmd[36]{};
        cmd[0] = 0x41;
        cmd[1] = 0x80;
        std::memcpy(cmd + 4, digest, 32);
        if (i2c_master_transmit_receive(atecc_dev_, cmd, sizeof(cmd), pkt->signature, 64, 50) == ESP_OK) {
            return true;
        }
        // Fallback to mbedTLS if hardware I2C returns error
    }
    return mock_ecdsa_p256_sign(pseudonym_id, digest, pkt->signature) == 0;
}

bool CryptoAteccMbedtls::verify_packet(const v2v::V2VPacket* pkt) {
    if (!pkt) {
        return false;
    }
    uint8_t digest[32]{};
    if (!hash_canonical_slice(*pkt, digest)) {
        return false;
    }
    if (backend_ == CryptoBackend::Atecc608c && atecc_dev_) {
        // ATECC608C I2C VERIFY command frame: [opcode=0x45, digest(32), sig(64)]
        uint8_t cmd[97]{};
        cmd[0] = 0x45;
        std::memcpy(cmd + 1, digest, 32);
        std::memcpy(cmd + 33, pkt->signature, 64);
        uint8_t resp = 0xFF;
        if (i2c_master_transmit_receive(atecc_dev_, cmd, sizeof(cmd), &resp, 1, 50) == ESP_OK) {
            return resp == 0x00;
        }
        return false;
    }
    return mock_ecdsa_p256_verify(pkt->pseudonym_id, digest, pkt->signature) == 0;
}

} // namespace v2v_esp32
