#include "sim_hal.hpp"

#include <chrono>
#include <cstring>

namespace v2v_sim {

namespace {

constexpr uint32_t kSha256K[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
};

inline uint32_t rotr(uint32_t x, uint32_t n) {
    return (x >> n) | (x << (32 - n));
}

struct Sha256 {
    uint32_t state[8];
    uint8_t buf[64];
    uint64_t total_len;
    size_t buf_len;

    void init() {
        state[0] = 0x6a09e667u;
        state[1] = 0xbb67ae85u;
        state[2] = 0x3c6ef372u;
        state[3] = 0xa54ff53au;
        state[4] = 0x510e527fu;
        state[5] = 0x9b05688cu;
        state[6] = 0x1f83d9abu;
        state[7] = 0x5be0cd19u;
        total_len = 0;
        buf_len = 0;
    }

    void compress(const uint8_t block[64]) {
        uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            w[i] = (static_cast<uint32_t>(block[i * 4]) << 24) |
                   (static_cast<uint32_t>(block[i * 4 + 1]) << 16) |
                   (static_cast<uint32_t>(block[i * 4 + 2]) << 8) |
                   static_cast<uint32_t>(block[i * 4 + 3]);
        }
        for (int i = 16; i < 64; ++i) {
            uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
        uint32_t e = state[4], f = state[5], g = state[6], h = state[7];
        for (int i = 0; i < 64; ++i) {
            uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t temp1 = h + S1 + ch + kSha256K[i] + w[i];
            uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t temp2 = S0 + maj;
            h = g; g = f; f = e; e = d + temp1;
            d = c; c = b; b = a; a = temp1 + temp2;
        }
        state[0] += a; state[1] += b; state[2] += c; state[3] += d;
        state[4] += e; state[5] += f; state[6] += g; state[7] += h;
    }

    void update(const uint8_t* data, size_t len) {
        total_len += len;
        size_t i = 0;
        if (buf_len > 0) {
            while (i < len && buf_len < 64) {
                buf[buf_len++] = data[i++];
            }
            if (buf_len == 64) {
                compress(buf);
                buf_len = 0;
            }
        }
        while (i + 64 <= len) {
            compress(data + i);
            i += 64;
        }
        while (i < len) {
            buf[buf_len++] = data[i++];
        }
    }

    void finish(uint8_t out[32]) {
        uint64_t bit_len = total_len * 8ULL;
        buf[buf_len++] = 0x80;
        if (buf_len > 56) {
            while (buf_len < 64) {
                buf[buf_len++] = 0x00;
            }
            compress(buf);
            buf_len = 0;
        }
        while (buf_len < 56) {
            buf[buf_len++] = 0x00;
        }
        for (int i = 0; i < 8; ++i) {
            buf[56 + i] = static_cast<uint8_t>((bit_len >> ((7 - i) * 8)) & 0xFF);
        }
        compress(buf);
        for (int i = 0; i < 8; ++i) {
            out[i * 4] = static_cast<uint8_t>((state[i] >> 24) & 0xFF);
            out[i * 4 + 1] = static_cast<uint8_t>((state[i] >> 16) & 0xFF);
            out[i * 4 + 2] = static_cast<uint8_t>((state[i] >> 8) & 0xFF);
            out[i * 4 + 3] = static_cast<uint8_t>(state[i] & 0xFF);
        }
    }
};

void derive_key(uint32_t pseudonym_id, uint8_t key[32]) {
    uint8_t seed[16] = {'V', '2', 'V', '-', 'S', 'I', 'M', '-', 'K', 'E', 'Y', '-', 0, 0, 0, 0};
    seed[12] = static_cast<uint8_t>(pseudonym_id & 0xFF);
    seed[13] = static_cast<uint8_t>((pseudonym_id >> 8) & 0xFF);
    seed[14] = static_cast<uint8_t>((pseudonym_id >> 16) & 0xFF);
    seed[15] = static_cast<uint8_t>((pseudonym_id >> 24) & 0xFF);
    Sha256 h;
    h.init();
    h.update(seed, sizeof(seed));
    h.finish(key);
}

void hmac_sha256(const uint8_t key[32], const uint8_t* msg, size_t len, uint8_t out[32]) {
    uint8_t ipad[64];
    uint8_t opad[64];
    for (int i = 0; i < 32; ++i) {
        ipad[i] = static_cast<uint8_t>(key[i] ^ 0x36);
        opad[i] = static_cast<uint8_t>(key[i] ^ 0x5c);
    }
    for (int i = 32; i < 64; ++i) {
        ipad[i] = 0x36;
        opad[i] = 0x5c;
    }
    uint8_t inner[32];
    Sha256 hi;
    hi.init();
    hi.update(ipad, 64);
    hi.update(msg, len);
    hi.finish(inner);

    Sha256 ho;
    ho.init();
    ho.update(opad, 64);
    ho.update(inner, 32);
    ho.finish(out);
}

uint32_t hal_now_ms(void* ctx) {
    return static_cast<SimHalState*>(ctx)->sim_now_ms;
}

uint64_t hal_now_us(void* ctx) {
    (void)ctx;
    auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

bool hal_radio_tx(void* ctx, const uint8_t* data, uint16_t len, int8_t tx_power_dbm) {
    auto* st = static_cast<SimHalState*>(ctx);
    if (len != 108 || st->tx_count >= SimHalState::kTxRingCap) {
        return false;
    }
    TxCaptureEntry& slot = st->tx_ring[st->tx_count++];
    std::memcpy(slot.data, data, 108);
    slot.tx_power_dbm = tx_power_dbm;
    slot.is_relay = 0;
    return true;
}

bool hal_crypto_verify(void* ctx, const v2v::V2VPacket* pkt) {
    (void)ctx;
    return sim_hal_verify_packet(pkt);
}

bool hal_crypto_sign(void* ctx, v2v::V2VPacket* pkt, uint32_t pseudonym_id) {
    (void)ctx;
    sim_hal_sign_packet(pseudonym_id, pkt);
    return true;
}

void hal_alert_trigger(void* ctx, v2v::AlertLevel level, uint32_t peer_id, float tcpa_s, float dcpa_m) {
    auto* st = static_cast<SimHalState*>(ctx);
    st->alert_fired = true;
    st->last_alert_level = level;
    st->last_alert_peer = peer_id;
    st->last_alert_tcpa = tcpa_s;
    st->last_alert_dcpa = dcpa_m;
}

} // namespace

void sim_hal_init(SimHalState* state, v2v::V2VHalOps* out_ops) {
    *state = SimHalState{};
    out_ops->user_ctx = state;
    out_ops->now_ms = &hal_now_ms;
    out_ops->now_us = &hal_now_us;
    out_ops->radio_tx = &hal_radio_tx;
    out_ops->crypto_verify_ecdsa = &hal_crypto_verify;
    out_ops->crypto_sign_ecdsa = &hal_crypto_sign;
    out_ops->alert_trigger = &hal_alert_trigger;
}

void sim_hal_sign_packet(uint32_t pseudonym_id, v2v::V2VPacket* pkt) {
    uint8_t slice[38];
    v2v::build_signed_slice(*pkt, slice);
    uint8_t key[32];
    derive_key(pseudonym_id, key);
    hmac_sha256(key, slice, sizeof(slice), pkt->signature);

    Sha256 h2;
    h2.init();
    h2.update(pkt->signature, 32);
    h2.update(slice, sizeof(slice));
    h2.finish(pkt->signature + 32);

    uint8_t pub_hash[32];
    Sha256 hp;
    hp.init();
    hp.update(key, 32);
    hp.finish(pub_hash);
    std::memcpy(pkt->cert_hash, pub_hash, 6);
}

bool sim_hal_verify_packet(const v2v::V2VPacket* pkt) {
    if (!pkt) {
        return false;
    }
    v2v::V2VPacket expected = *pkt;
    sim_hal_sign_packet(pkt->pseudonym_id, &expected);
    uint8_t diff = 0;
    for (int i = 0; i < 64; ++i) {
        diff |= static_cast<uint8_t>(pkt->signature[i] ^ expected.signature[i]);
    }
    for (int i = 0; i < 6; ++i) {
        diff |= static_cast<uint8_t>(pkt->cert_hash[i] ^ expected.cert_hash[i]);
    }
    return diff == 0;
}

} // namespace v2v_sim
