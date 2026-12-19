#pragma once

#include "esp_timer.h"
#include <cstddef>
#include <cstdint>

using uart_port_t = int;

struct mock_uart_state_t {
    const uint8_t* rx_data;
    size_t rx_len;
    size_t rx_pos;
};

inline int uart_read_bytes(uart_port_t uart_num, void* buf, uint32_t length, uint32_t ticks_to_wait) {
    (void)uart_num;
    (void)ticks_to_wait;
    auto* st = static_cast<mock_uart_state_t*>(buf); // unused
    (void)st;
    (void)length;
    return 0;
}

int mock_uart_read(uart_port_t uart_num, uint8_t* buf, size_t max_len);
void mock_uart_bind(uart_port_t uart_num, const uint8_t* data, size_t len);
