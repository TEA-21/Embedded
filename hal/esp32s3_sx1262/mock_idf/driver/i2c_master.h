#pragma once

#include "esp_timer.h"
#include <cstddef>
#include <cstdint>

struct i2c_master_dev_handle_t_impl {
    void* user_ctx;
    int (*write_fn)(void* ctx, const uint8_t* wr, size_t wr_len);
    int (*write_read_fn)(void* ctx, const uint8_t* wr, size_t wr_len, uint8_t* rd, size_t rd_len);
};

using i2c_master_dev_handle_t = i2c_master_dev_handle_t_impl*;

inline esp_err_t i2c_master_transmit(i2c_master_dev_handle_t dev, const uint8_t* write_buffer,
                                     size_t write_size, int xfer_timeout_ms) {
    (void)xfer_timeout_ms;
    if (!dev || !dev->write_fn) {
        return ESP_FAIL;
    }
    return dev->write_fn(dev->user_ctx, write_buffer, write_size);
}

inline esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t dev, const uint8_t* write_buffer,
                                             size_t write_size, uint8_t* read_buffer,
                                             size_t read_size, int xfer_timeout_ms) {
    (void)xfer_timeout_ms;
    if (!dev || !dev->write_read_fn) {
        return ESP_FAIL;
    }
    return dev->write_read_fn(dev->user_ctx, write_buffer, write_size, read_buffer, read_size);
}
