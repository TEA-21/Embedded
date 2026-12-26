#pragma once

#include "driver/i2c_master.h"
#include "packet.hpp"

#include <cstdint>

namespace v2v_esp32 {

enum class CryptoBackend : uint8_t {
    MbedTls = 0,
    Atecc608c = 1,
};

// ATECC608C CRC-16 (init 0x0000, polynomial 0x8005, bit-reflected per DS40001927).
uint16_t atecc_crc16(const uint8_t* data, size_t len);

// Dual-backend ECDSA P-256 signer/verifier over canonical TTL-masked bytes [0..37].
class CryptoAteccMbedtls {
public:
    bool init(CryptoBackend backend, i2c_master_dev_handle_t atecc_dev = nullptr);
    bool generate_ephemeral_keypair(uint32_t pseudonym_id, uint8_t out_pubkey_65[65] = nullptr);
    bool rotate_local_keypair(uint32_t old_pseudonym_id, uint32_t new_pseudonym_id,
                              uint8_t out_pubkey_65[65] = nullptr);
    bool get_local_pubkey(uint8_t out_pubkey_65[65]) const;
    bool get_local_cert_hash(uint8_t out_hash[6]) const;
    bool register_peer_pubkey(uint32_t pseudonym_id, const uint8_t pubkey_65[65]);
    bool unregister_peer_pubkey(uint32_t pseudonym_id);
    bool sign_packet(uint32_t pseudonym_id, v2v::V2VPacket* pkt);
    bool verify_packet(const v2v::V2VPacket* pkt);
    CryptoBackend backend() const { return backend_; }

private:
    static constexpr int kMaxPeerKeys = 32;

    struct PeerKeyEntry {
        bool used = false;
        uint32_t pseudonym_id = 0;
        uint8_t pubkey_65[65]{};
        uint8_t cert_hash[6]{};
    };

    bool atecc_transact(uint8_t opcode, uint8_t p1, uint16_t p2, const uint8_t* data,
                        size_t data_len, uint8_t* resp_data, size_t expected_resp_len);
    bool hash_canonical_slice(const v2v::V2VPacket& pkt, uint8_t digest[32]);
    const PeerKeyEntry* find_peer_key(uint32_t pseudonym_id) const;

    CryptoBackend backend_ = CryptoBackend::MbedTls;
    i2c_master_dev_handle_t atecc_dev_ = nullptr;
    bool has_local_key_ = false;
    uint32_t local_pseudonym_id_ = 0;
    uint8_t local_priv_d_[32]{};
    uint8_t local_pubkey_65_[65]{};
    PeerKeyEntry peer_keys_[kMaxPeerKeys]{};
};

} // namespace v2v_esp32
