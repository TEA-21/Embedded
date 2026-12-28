#include "crypto_atecc_mbedtls.hpp"

#include "mbedtls/ecdsa.h"
#include "mbedtls/sha256.h"
#if defined(ESP_PLATFORM)
#include "esp_random.h"
#include "mbedtls/ecp.h"
#endif

#include <cstring>

namespace v2v_esp32 {

uint16_t atecc_crc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0x0000;
    for (size_t i = 0; i < len; ++i) {
        for (uint8_t shift = 0x01; shift > 0x00; shift = static_cast<uint8_t>(shift << 1)) {
            uint8_t data_bit = (data[i] & shift) ? 1U : 0U;
            uint8_t crc_bit = static_cast<uint8_t>(crc >> 15);
            crc = static_cast<uint16_t>(crc << 1);
            if (data_bit != crc_bit) {
                crc = static_cast<uint16_t>(crc ^ 0x8005U);
            }
        }
    }
    return crc;
}

#if defined(ESP_PLATFORM)
namespace {

int esp_rng_cb(void* /*ctx*/, unsigned char* output, size_t len) {
    esp_fill_random(output, len);
    return 0;
}

} // namespace
#endif

CryptoAteccMbedtls::~CryptoAteccMbedtls() {
    free_ecp_groups();
}

void CryptoAteccMbedtls::free_ecp_groups() {
#if defined(ESP_PLATFORM)
    if (groups_loaded_) {
        mbedtls_ecp_group_free(&sign_grp_);
        mbedtls_ecp_group_free(&verify_grp_);
        groups_loaded_ = false;
    }
#endif
}

void CryptoAteccMbedtls::reset() {
    free_ecp_groups();
    backend_ = CryptoBackend::MbedTls;
    atecc_dev_ = nullptr;
    has_local_key_ = false;
    local_pseudonym_id_ = 0;
    std::memset(local_priv_d_, 0, sizeof(local_priv_d_));
    std::memset(local_pubkey_65_, 0, sizeof(local_pubkey_65_));
    for (auto& entry : peer_keys_) {
        entry = PeerKeyEntry{};
    }
}

bool CryptoAteccMbedtls::init(CryptoBackend backend, i2c_master_dev_handle_t atecc_dev) {
    reset();
    backend_ = backend;
    atecc_dev_ = atecc_dev;
    if (backend_ == CryptoBackend::Atecc608c && !atecc_dev_) {
        return false;
    }
#if defined(ESP_PLATFORM)
    mbedtls_ecp_group_init(&sign_grp_);
    mbedtls_ecp_group_init(&verify_grp_);
    groups_loaded_ = true;

    bool ok = (mbedtls_ecp_group_load(&sign_grp_, MBEDTLS_ECP_DP_SECP256R1) == 0 &&
               mbedtls_ecp_group_load(&verify_grp_, MBEDTLS_ECP_DP_SECP256R1) == 0);
    if (ok) {
        mbedtls_mpi k;
        mbedtls_ecp_point tmp_Q;
        mbedtls_mpi_init(&k);
        mbedtls_ecp_point_init(&tmp_Q);
        // Pre-warm comb tables (grp.T) once during startup so hot-path sign/verify allocate 0 B.
        ok = (mbedtls_mpi_lset(&k, 2) == 0 &&
              mbedtls_ecp_mul(&sign_grp_, &tmp_Q, &k, &sign_grp_.G, &esp_rng_cb, nullptr) == 0 &&
              mbedtls_ecp_mul(&verify_grp_, &tmp_Q, &k, &verify_grp_.G, &esp_rng_cb, nullptr) == 0);
        mbedtls_ecp_point_free(&tmp_Q);
        mbedtls_mpi_free(&k);
    }
    if (!ok) {
        free_ecp_groups();
        return false;
    }
#endif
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

bool CryptoAteccMbedtls::atecc_transact(uint8_t opcode, uint8_t p1, uint16_t p2,
                                        const uint8_t* data, size_t data_len,
                                        uint8_t* resp_data, size_t expected_resp_len) {
    if (!atecc_dev_ || (data_len > 0 && !data) || (expected_resp_len > 0 && !resp_data)) {
        return false;
    }
    const size_t tx_len = data_len + 8;
    const size_t rx_len = expected_resp_len + 3;
    uint8_t tx[140]{};
    uint8_t rx[72]{};
    if (tx_len > sizeof(tx) || rx_len > sizeof(rx)) {
        return false;
    }

    tx[0] = 0x03; // Command word address
    tx[1] = static_cast<uint8_t>(data_len + 7);
    tx[2] = opcode;
    tx[3] = p1;
    tx[4] = static_cast<uint8_t>(p2 & 0xFF);
    tx[5] = static_cast<uint8_t>((p2 >> 8) & 0xFF);
    if (data_len > 0) {
        std::memcpy(tx + 6, data, data_len);
    }
    const uint16_t tx_crc = atecc_crc16(tx + 1, tx_len - 3);
    tx[tx_len - 2] = static_cast<uint8_t>(tx_crc & 0xFF);
    tx[tx_len - 1] = static_cast<uint8_t>((tx_crc >> 8) & 0xFF);

    // Note: Real silicon bring-up adds wake pulse + per-opcode execution delay before read.
    if (i2c_master_transmit_receive(atecc_dev_, tx, tx_len, rx, rx_len, 50) != ESP_OK) {
        return false;
    }
    if (rx[0] != static_cast<uint8_t>(rx_len)) {
        return false;
    }
    const uint16_t rx_crc = atecc_crc16(rx, expected_resp_len + 1);
    const uint16_t rx_crc_wire = static_cast<uint16_t>(rx[expected_resp_len + 1]) |
                                 static_cast<uint16_t>(static_cast<uint16_t>(rx[expected_resp_len + 2]) << 8);
    if (rx_crc != rx_crc_wire) {
        return false;
    }
    if (expected_resp_len > 0) {
        std::memcpy(resp_data, rx + 1, expected_resp_len);
    }
    return true;
}

bool CryptoAteccMbedtls::register_peer_pubkey(uint32_t pseudonym_id, const uint8_t pubkey_65[65]) {
    if (!pubkey_65 || pubkey_65[0] != 0x04) {
        return false;
    }
    uint8_t pub_digest[32]{};
    if (mbedtls_sha256(pubkey_65, 65, pub_digest, 0) != 0) {
        return false;
    }
    int free_idx = -1;
    for (int i = 0; i < kMaxPeerKeys; ++i) {
        if (peer_keys_[i].used && peer_keys_[i].pseudonym_id == pseudonym_id) {
            std::memcpy(peer_keys_[i].pubkey_65, pubkey_65, 65);
            std::memcpy(peer_keys_[i].cert_hash, pub_digest, 6);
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
    std::memcpy(peer_keys_[free_idx].cert_hash, pub_digest, 6);
    return true;
}

bool CryptoAteccMbedtls::unregister_peer_pubkey(uint32_t pseudonym_id) {
    for (int i = 0; i < kMaxPeerKeys; ++i) {
        if (peer_keys_[i].used && peer_keys_[i].pseudonym_id == pseudonym_id) {
            peer_keys_[i] = PeerKeyEntry{};
            return true;
        }
    }
    return false;
}

bool CryptoAteccMbedtls::get_local_pubkey(uint8_t out_pubkey_65[65]) const {
    if (!has_local_key_ || !out_pubkey_65) {
        return false;
    }
    std::memcpy(out_pubkey_65, local_pubkey_65_, 65);
    return true;
}

bool CryptoAteccMbedtls::get_local_cert_hash(uint8_t out_hash[6]) const {
    if (!has_local_key_ || !out_hash) {
        return false;
    }
    uint8_t pub_digest[32]{};
    if (mbedtls_sha256(local_pubkey_65_, sizeof(local_pubkey_65_), pub_digest, 0) != 0) {
        return false;
    }
    std::memcpy(out_hash, pub_digest, 6);
    return true;
}

bool CryptoAteccMbedtls::snapshot_local_privkey(uint8_t out_priv_d[32]) const {
    if (!has_local_key_ || !out_priv_d) {
        return false;
    }
    std::memcpy(out_priv_d, local_priv_d_, sizeof(local_priv_d_));
    return true;
}

bool CryptoAteccMbedtls::lookup_peer_pubkey(uint32_t pseudonym_id, uint8_t out_pubkey_65[65]) const {
    if (!out_pubkey_65) {
        return false;
    }
    const PeerKeyEntry* entry = find_peer_key(pseudonym_id);
    if (!entry) {
        return false;
    }
    std::memcpy(out_pubkey_65, entry->pubkey_65, sizeof(entry->pubkey_65));
    return true;
}

bool CryptoAteccMbedtls::rotate_local_keypair(uint32_t old_pseudonym_id, uint32_t new_pseudonym_id,
                                              uint8_t out_pubkey_65[65]) {
    unregister_peer_pubkey(old_pseudonym_id);
    return generate_ephemeral_keypair(new_pseudonym_id, out_pubkey_65);
}

bool CryptoAteccMbedtls::generate_ephemeral_keypair(uint32_t pseudonym_id, uint8_t out_pubkey_65[65]) {
    if (backend_ == CryptoBackend::Atecc608c && atecc_dev_) {
        uint8_t pub_xy[64]{};
        if (!atecc_transact(0x40, 0x04, 0x0000, nullptr, 0, pub_xy, sizeof(pub_xy))) {
            return false;
        }
        std::memset(local_priv_d_, 0, sizeof(local_priv_d_));
        local_pubkey_65_[0] = 0x04;
        std::memcpy(local_pubkey_65_ + 1, pub_xy, sizeof(pub_xy));
        has_local_key_ = true;
        local_pseudonym_id_ = pseudonym_id;
        bool ok = register_peer_pubkey(pseudonym_id, local_pubkey_65_);
        if (ok && out_pubkey_65) {
            std::memcpy(out_pubkey_65, local_pubkey_65_, sizeof(local_pubkey_65_));
        }
        return ok;
    }
#if defined(ESP_PLATFORM)
    if (!groups_loaded_) {
        return false;
    }
    mbedtls_mpi d;
    mbedtls_ecp_point Q;
    mbedtls_mpi_init(&d);
    mbedtls_ecp_point_init(&Q);

    bool ok = false;
    size_t olen = 0;
    if (mbedtls_ecp_gen_keypair(&sign_grp_, &d, &Q, &esp_rng_cb, nullptr) == 0 &&
        mbedtls_mpi_write_binary(&d, local_priv_d_, sizeof(local_priv_d_)) == 0 &&
        mbedtls_ecp_point_write_binary(&sign_grp_, &Q, MBEDTLS_ECP_PF_UNCOMPRESSED,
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

bool CryptoAteccMbedtls::sign_packet_mbedtls_with_privkey(uint32_t pseudonym_id,
                                                          const uint8_t priv_d[32],
                                                          v2v::V2VPacket* pkt) {
    if (!pkt || !priv_d) {
        return false;
    }
    uint8_t digest[32]{};
    if (!hash_canonical_slice(*pkt, digest)) {
        return false;
    }
#if defined(ESP_PLATFORM)
    (void)pseudonym_id;
    if (!groups_loaded_) {
        return false;
    }
    mbedtls_mpi d;
    mbedtls_mpi r;
    mbedtls_mpi s;
    mbedtls_mpi_init(&d);
    mbedtls_mpi_init(&r);
    mbedtls_mpi_init(&s);

    bool ok = false;
    if (mbedtls_mpi_read_binary(&d, priv_d, 32) == 0 &&
        mbedtls_ecdsa_sign(&sign_grp_, &r, &s, &d, digest, sizeof(digest), &esp_rng_cb, nullptr) == 0 &&
        mbedtls_mpi_write_binary(&r, pkt->signature, 32) == 0 &&
        mbedtls_mpi_write_binary(&s, pkt->signature + 32, 32) == 0) {
        ok = true;
    }

    mbedtls_mpi_free(&s);
    mbedtls_mpi_free(&r);
    mbedtls_mpi_free(&d);
    return ok;
#else
    (void)priv_d;
    return mock_ecdsa_p256_sign(pseudonym_id, digest, pkt->signature) == 0;
#endif
}

bool CryptoAteccMbedtls::verify_packet_mbedtls_with_pubkey(const v2v::V2VPacket* pkt,
                                                           const uint8_t pubkey_65[65]) {
    if (!pkt || !pubkey_65) {
        return false;
    }
    uint8_t digest[32]{};
    if (!hash_canonical_slice(*pkt, digest)) {
        return false;
    }
#if defined(ESP_PLATFORM)
    if (!groups_loaded_) {
        return false;
    }
    mbedtls_ecp_point Q;
    mbedtls_mpi r;
    mbedtls_mpi s;
    mbedtls_ecp_point_init(&Q);
    mbedtls_mpi_init(&r);
    mbedtls_mpi_init(&s);

    bool ok = false;
    if (mbedtls_ecp_point_read_binary(&verify_grp_, &Q, pubkey_65, 65) == 0 &&
        mbedtls_mpi_read_binary(&r, pkt->signature, 32) == 0 &&
        mbedtls_mpi_read_binary(&s, pkt->signature + 32, 32) == 0 &&
        mbedtls_ecdsa_verify(&verify_grp_, digest, sizeof(digest), &Q, &r, &s) == 0) {
        ok = true;
    }

    mbedtls_mpi_free(&s);
    mbedtls_mpi_free(&r);
    mbedtls_ecp_point_free(&Q);
    return ok;
#else
    (void)pubkey_65;
    return mock_ecdsa_p256_verify(pkt->pseudonym_id, digest, pkt->signature) == 0;
#endif
}

bool CryptoAteccMbedtls::sign_packet(uint32_t pseudonym_id, v2v::V2VPacket* pkt) {
    if (!pkt) {
        return false;
    }
    if (backend_ == CryptoBackend::Atecc608c && atecc_dev_) {
        uint8_t digest[32]{};
        if (!hash_canonical_slice(*pkt, digest)) {
            return false;
        }
        uint8_t nonce_status = 0xFF;
        if (atecc_transact(0x16, 0x03, 0x0000, digest, sizeof(digest), &nonce_status, 1) &&
            nonce_status == 0x00 &&
            atecc_transact(0x41, 0x80, 0x0000, nullptr, 0, pkt->signature, 64)) {
            return true;
        }
        // Fallback to mbedTLS / host mock if hardware I2C returns error.
    }
    if (!has_local_key_ && !generate_ephemeral_keypair(pseudonym_id)) {
        return false;
    }
    return sign_packet_mbedtls_with_privkey(pseudonym_id, local_priv_d_, pkt);
}

bool CryptoAteccMbedtls::verify_packet(const v2v::V2VPacket* pkt) {
    if (!pkt) {
        return false;
    }
    const PeerKeyEntry* entry = find_peer_key(pkt->pseudonym_id);
    if (!entry) {
        return false;
    }
    if (backend_ == CryptoBackend::Atecc608c && atecc_dev_) {
        uint8_t digest[32]{};
        if (!hash_canonical_slice(*pkt, digest)) {
            return false;
        }
        uint8_t nonce_status = 0xFF;
        if (!atecc_transact(0x16, 0x03, 0x0000, digest, sizeof(digest), &nonce_status, 1) ||
            nonce_status != 0x00) {
            return false;
        }
        uint8_t verify_data[128]{};
        std::memcpy(verify_data, pkt->signature, 64);
        std::memcpy(verify_data + 64, entry->pubkey_65 + 1, 64);
        uint8_t verify_status = 0xFF;
        if (atecc_transact(0x45, 0x02, 0x0004, verify_data, sizeof(verify_data), &verify_status, 1)) {
            return verify_status == 0x00;
        }
        return false;
    }
    return verify_packet_mbedtls_with_pubkey(pkt, entry->pubkey_65);
}

} // namespace v2v_esp32
