#include "crypto_atecc_mbedtls.hpp"

#include "mbedtls/ecdsa.h"
#include "mbedtls/sha256.h"
#if defined(ESP_PLATFORM)
#include "esp_random.h"
#include "mbedtls/ecp.h"
#endif

#include <cstring>

namespace v2v_esp32 {

#if defined(ESP_PLATFORM)
namespace {

int esp_rng_cb(void* /*ctx*/, unsigned char* output, size_t len) {
    esp_fill_random(output, len);
    return 0;
}

} // namespace
#endif

bool CryptoAteccMbedtls::init(CryptoBackend backend, i2c_master_dev_handle_t atecc_dev) {
    backend_ = backend;
    atecc_dev_ = atecc_dev;
    has_local_key_ = false;
    local_pseudonym_id_ = 0;
    std::memset(local_priv_d_, 0, sizeof(local_priv_d_));
    std::memset(local_pubkey_65_, 0, sizeof(local_pubkey_65_));
    for (auto& entry : peer_keys_) {
        entry = PeerKeyEntry{};
    }
    if (backend_ == CryptoBackend::Atecc608c && !atecc_dev_) {
        return false;
    }
    return true;
}

const CryptoAteccMbedtls::PeerKeyEntry* CryptoAteccMbedtls::find_peer_key(uint32_t pseudonym_id) const {
    for (int i = 0; i < kMaxPeerKeys; ++i) {
        if (peer_keys_[i].used && peer_keys_[i].pseudonym_id == pseudonym_id) {
            return &peer_keys_[i];
        }
    }
    return nullptr;
}

bool CryptoAteccMbedtls::register_peer_pubkey(uint32_t pseudonym_id, const uint8_t pubkey_65[65]) {
    if (!pubkey_65 || pubkey_65[0] != 0x04) {
        return false;
    }
    int free_idx = -1;
    for (int i = 0; i < kMaxPeerKeys; ++i) {
        if (peer_keys_[i].used && peer_keys_[i].pseudonym_id == pseudonym_id) {
            std::memcpy(peer_keys_[i].pubkey_65, pubkey_65, 65);
            return true;
        }
        if (!peer_keys_[i].used && free_idx < 0) {
            free_idx = i;
        }
    }
    if (free_idx < 0) {
        return false;
    }
    peer_keys_[free_idx].used = true;
    peer_keys_[free_idx].pseudonym_id = pseudonym_id;
    std::memcpy(peer_keys_[free_idx].pubkey_65, pubkey_65, 65);
    return true;
}

bool CryptoAteccMbedtls::get_local_pubkey(uint8_t out_pubkey_65[65]) const {
    if (!has_local_key_ || !out_pubkey_65) {
        return false;
    }
    std::memcpy(out_pubkey_65, local_pubkey_65_, 65);
    return true;
}

bool CryptoAteccMbedtls::generate_ephemeral_keypair(uint32_t pseudonym_id, uint8_t out_pubkey_65[65]) {
#if defined(ESP_PLATFORM)
    mbedtls_ecp_group grp;
    mbedtls_mpi d;
    mbedtls_ecp_point Q;
    mbedtls_ecp_group_init(&grp);
    mbedtls_mpi_init(&d);
    mbedtls_ecp_point_init(&Q);

    bool ok = false;
    size_t olen = 0;
    if (mbedtls_ecp_group_load(&grp, MBEDTLS_ECP_DP_SECP256R1) == 0 &&
        mbedtls_ecp_gen_keypair(&grp, &d, &Q, &esp_rng_cb, nullptr) == 0 &&
        mbedtls_mpi_write_binary(&d, local_priv_d_, sizeof(local_priv_d_)) == 0 &&
        mbedtls_ecp_point_write_binary(&grp, &Q, MBEDTLS_ECP_PF_UNCOMPRESSED,
                                       &olen, local_pubkey_65_, sizeof(local_pubkey_65_)) == 0 &&
        olen == sizeof(local_pubkey_65_)) {
        has_local_key_ = true;
        local_pseudonym_id_ = pseudonym_id;
        ok = register_peer_pubkey(pseudonym_id, local_pubkey_65_);
        if (ok && out_pubkey_65) {
            std::memcpy(out_pubkey_65, local_pubkey_65_, sizeof(local_pubkey_65_));
        }
    }

    mbedtls_ecp_point_free(&Q);
    mbedtls_mpi_free(&d);
    mbedtls_ecp_group_free(&grp);
    return ok;
#else
    local_pseudonym_id_ = pseudonym_id;
    std::memset(local_priv_d_, 0x5A, sizeof(local_priv_d_));
    std::memset(local_pubkey_65_, 0, sizeof(local_pubkey_65_));
    local_pubkey_65_[0] = 0x04;
    has_local_key_ = true;
    bool ok = register_peer_pubkey(pseudonym_id, local_pubkey_65_);
    if (ok && out_pubkey_65) {
        std::memcpy(out_pubkey_65, local_pubkey_65_, sizeof(local_pubkey_65_));
    }
    return ok;
#endif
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
#if defined(ESP_PLATFORM)
    if (!has_local_key_ && !generate_ephemeral_keypair(pseudonym_id)) {
        return false;
    }
    mbedtls_ecp_group grp;
    mbedtls_mpi d;
    mbedtls_mpi r;
    mbedtls_mpi s;
    mbedtls_ecp_group_init(&grp);
    mbedtls_mpi_init(&d);
    mbedtls_mpi_init(&r);
    mbedtls_mpi_init(&s);

    bool ok = false;
    if (mbedtls_ecp_group_load(&grp, MBEDTLS_ECP_DP_SECP256R1) == 0 &&
        mbedtls_mpi_read_binary(&d, local_priv_d_, sizeof(local_priv_d_)) == 0 &&
        mbedtls_ecdsa_sign(&grp, &r, &s, &d, digest, sizeof(digest), &esp_rng_cb, nullptr) == 0 &&
        mbedtls_mpi_write_binary(&r, pkt->signature, 32) == 0 &&
        mbedtls_mpi_write_binary(&s, pkt->signature + 32, 32) == 0) {
        ok = true;
    }

    mbedtls_mpi_free(&s);
    mbedtls_mpi_free(&r);
    mbedtls_mpi_free(&d);
    mbedtls_ecp_group_free(&grp);
    return ok;
#else
    return mock_ecdsa_p256_sign(pseudonym_id, digest, pkt->signature) == 0;
#endif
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
#if defined(ESP_PLATFORM)
    const PeerKeyEntry* entry = find_peer_key(pkt->pseudonym_id);
    if (!entry) {
        return false;
    }
    mbedtls_ecp_group grp;
    mbedtls_ecp_point Q;
    mbedtls_mpi r;
    mbedtls_mpi s;
    mbedtls_ecp_group_init(&grp);
    mbedtls_ecp_point_init(&Q);
    mbedtls_mpi_init(&r);
    mbedtls_mpi_init(&s);

    bool ok = false;
    if (mbedtls_ecp_group_load(&grp, MBEDTLS_ECP_DP_SECP256R1) == 0 &&
        mbedtls_ecp_point_read_binary(&grp, &Q, entry->pubkey_65, sizeof(entry->pubkey_65)) == 0 &&
        mbedtls_mpi_read_binary(&r, pkt->signature, 32) == 0 &&
        mbedtls_mpi_read_binary(&s, pkt->signature + 32, 32) == 0 &&
        mbedtls_ecdsa_verify(&grp, digest, sizeof(digest), &Q, &r, &s) == 0) {
        ok = true;
    }

    mbedtls_mpi_free(&s);
    mbedtls_mpi_free(&r);
    mbedtls_ecp_point_free(&Q);
    mbedtls_ecp_group_free(&grp);
    return ok;
#else
    return mock_ecdsa_p256_verify(pkt->pseudonym_id, digest, pkt->signature) == 0;
#endif
}

} // namespace v2v_esp32
