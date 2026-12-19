#pragma once

#include "esp_timer.h"
#include <cstddef>
#include <cstdint>

struct spi_device_handle_t_impl {
    void* user_ctx;
    int (*transfer_fn)(void* ctx, const uint8_t* tx, uint8_t* rx, size_t len_bytes);
};

using spi_device_handle_t = spi_device_handle_t_impl*;

struct spi_transaction_t {
    uint32_t flags;
    uint16_t cmd;
    uint64_t addr;
    size_t length;    // bits
    size_t rxlength;  // bits
    void* user;
    const void* tx_buffer;
    void* rx_buffer;
};

inline esp_err_t spi_device_transmit(spi_device_handle_t handle, spi_transaction_t* trans) {
    if (!handle || !trans || !handle->transfer_fn) {
        return ESP_FAIL;
    }
    const size_t nbytes = (trans->length + 7U) / 8U;
    const auto* tx = static_cast<const uint8_t*>(trans->tx_buffer);
    auto* rx = static_cast<uint8_t*>(trans->rx_buffer);
    return handle->transfer_fn(handle->user_ctx, tx, rx, nbytes);
}
