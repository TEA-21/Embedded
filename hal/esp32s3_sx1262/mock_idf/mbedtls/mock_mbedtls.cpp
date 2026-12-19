#include "mbedtls/ecdsa.h"
#include "mbedtls/sha256.h"
#include "esp_timer.h"
#include "driver/uart.h"

#include <cstring>

namespace {

int64_t g_mock_time_us = 0;
const uint8_t* g_uart_data[4]{};
size_t g_uart_len[4]{};
size_t g_uart_pos[4]{};

inline uint32_t rotr(uint32_t x, uint32_t n) {
    return (x >> n) | (x << (32U - n));
}

constexpr uint32_t kK[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90beffafu, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
};

struct ShaCtx {
    uint32_t h[8]{0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                  0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    uint8_t buf[64]{};
    uint64_t bits = 0;
    size_t len = 0;

    void compress(const uint8_t b[64]) {
        uint32_t w[64]{};
        for (int i = 0; i < 16; ++i) {
            w[i] = (static_cast<uint32_t>(b[i * 4]) << 24) | (static_cast<uint32_t>(b[i * 4 + 1]) << 16) |
                   (static_cast<uint32_t>(b[i * 4 + 2]) << 8) | static_cast<uint32_t>(b[i * 4 + 3]);
        }
        for (int i = 16; i < 64; ++i) {
            uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h[0], b0 = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i) {
            uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t t1 = hh + S1 + ch + kK[i] + w[i];
            uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            uint32_t maj = (a & b0) ^ (a & c) ^ (b0 & c);
            uint32_t t2 = S0 + maj;
            hh = g; g = f; f = e; e = d + t1;
            d = c; c = b0; b0 = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b0; h[2] += c; h[3] += d;
        h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }

    void update(const uint8_t* data, size_t n) {
        bits += static_cast<uint64_t>(n) * 8ULL;
        for (size_t i = 0; i < n; ++i) {
            buf[len++] = data[i];
            if (len == 64) {
                compress(buf);
                len = 0;
            }
        }
    }

    void finish(uint8_t out[32]) {
        buf[len++] = 0x80;
        if (len > 56) {
            while (len < 64) buf[len++] = 0;
            compress(buf);
            len = 0;
        }
        while (len < 56) buf[len++] = 0;
        for (int i = 7; i >= 0; --i) {
            buf[len++] = static_cast<uint8_t>((bits >> (i * 8)) & 0xFF);
        }
        compress(buf);
        for (int i = 0; i < 8; ++i) {
            out[i * 4] = static_cast<uint8_t>((h[i] >> 24) & 0xFF);
            out[i * 4 + 1] = static_cast<uint8_t>((h[i] >> 16) & 0xFF);
            out[i * 4 + 2] = static_cast<uint8_t>((h[i] >> 8) & 0xFF);
            out[i * 4 + 3] = static_cast<uint8_t>(h[i] & 0xFF);
        }
    }
};

void compute_tag(uint32_t pseudonym_id, const uint8_t digest[32], uint8_t out[64]) {
    uint8_t id_bytes[4]{
        static_cast<uint8_t>(pseudonym_id & 0xFF),
        static_cast<uint8_t>((pseudonym_id >> 8) & 0xFF),
        static_cast<uint8_t>((pseudonym_id >> 16) & 0xFF),
        static_cast<uint8_t>((pseudonym_id >> 24) & 0xFF),
    };
    const uint8_t domain_a[] = "V2V-ESP32-MOCK-ECDSA-R";
    const uint8_t domain_b[] = "V2V-ESP32-MOCK-ECDSA-S";
    ShaCtx r_ctx;
    r_ctx.update(domain_a, sizeof(domain_a) - 1);
    r_ctx.update(id_bytes, 4);
    r_ctx.update(digest, 32);
    r_ctx.finish(out);
    ShaCtx s_ctx;
    s_ctx.update(domain_b, sizeof(domain_b) - 1);
    s_ctx.update(id_bytes, 4);
    s_ctx.update(digest, 32);
    s_ctx.finish(out + 32);
}

} // namespace

extern "C" {

int64_t esp_timer_get_time(void) {
    return g_mock_time_us;
}

void mock_esp_timer_set_time_us(int64_t t_us) {
    g_mock_time_us = t_us;
}

int mbedtls_sha256(const unsigned char* input, size_t ilen, unsigned char output[32], int is224) {
    if (is224 != 0 || !output) {
        return -1;
    }
    ShaCtx ctx;
    if (input && ilen > 0) {
        ctx.update(input, ilen);
    }
    ctx.finish(output);
    return 0;
}

int mock_ecdsa_p256_sign(uint32_t pseudonym_id, const uint8_t digest[32], uint8_t sig_out[64]) {
    if (!digest || !sig_out) {
        return -1;
    }
    compute_tag(pseudonym_id, digest, sig_out);
    return 0;
}

int mock_ecdsa_p256_verify(uint32_t pseudonym_id, const uint8_t digest[32], const uint8_t sig[64]) {
    if (!digest || !sig) {
        return -1;
    }
    uint8_t expected[64]{};
    compute_tag(pseudonym_id, digest, expected);
    uint8_t diff = 0;
    for (int i = 0; i < 64; ++i) {
        diff |= static_cast<uint8_t>(expected[i] ^ sig[i]);
    }
    return diff == 0 ? 0 : -1;
}

} // extern "C"

void mock_uart_bind(uart_port_t uart_num, const uint8_t* data, size_t len) {
    if (uart_num < 0 || uart_num >= 4) {
        return;
    }
    g_uart_data[uart_num] = data;
    g_uart_len[uart_num] = len;
    g_uart_pos[uart_num] = 0;
}

int mock_uart_read(uart_port_t uart_num, uint8_t* buf, size_t max_len) {
    if (uart_num < 0 || uart_num >= 4 || !buf || !g_uart_data[uart_num]) {
        return 0;
    }
    size_t rem = g_uart_len[uart_num] - g_uart_pos[uart_num];
    size_t n = rem < max_len ? rem : max_len;
    if (n > 0) {
        std::memcpy(buf, g_uart_data[uart_num] + g_uart_pos[uart_num], n);
        g_uart_pos[uart_num] += n;
    }
    return static_cast<int>(n);
}
