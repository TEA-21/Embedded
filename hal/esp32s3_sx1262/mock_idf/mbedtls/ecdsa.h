#pragma once

#include <cstddef>
#include <cstdint>

#ifdef __cplusplus
extern "C" {
#endif

int mock_ecdsa_p256_sign(uint32_t pseudonym_id, const uint8_t digest[32], uint8_t sig_out[64]);
int mock_ecdsa_p256_verify(uint32_t pseudonym_id, const uint8_t digest[32], const uint8_t sig[64]);

#ifdef __cplusplus
}
#endif
