#pragma once

#include "driver/uart.h"
#include "sal.hpp"

#include <cstddef>
#include <cstdint>

namespace v2v_esp32 {

// Zero-alloc streaming NMEA ($GNRMC/$GNGGA) + UBX (NAV-PVT 0xB5 0x62 0x01 0x07) parser.
class GnssUartParser {
public:
    void reset();
    bool feed_bytes(const uint8_t* data, size_t len, v2v::VectorSample* out_sample);
    bool poll_uart(uart_port_t uart_num, v2v::VectorSample* out_sample);
    bool has_fix() const { return has_fix_; }
    const v2v::VectorSample& last_sample() const { return latest_; }

private:
    bool feed_byte(uint8_t b, v2v::VectorSample* out_sample);
    bool parse_nmea_line(const char* line, size_t len);
    bool parse_ubx_nav_pvt(const uint8_t* payload, size_t len);

    enum class State : uint8_t { Idle, Nmea, UbxSync2, UbxBody };
    State state_ = State::Idle;
    char nmea_buf_[128]{};
    size_t nmea_len_ = 0;

    uint8_t ubx_buf_[100]{}; // 4B hdr + 92B payload + 2B checksum = 98B
    size_t ubx_len_ = 0;
    uint16_t ubx_expected_payload_ = 0;

    v2v::VectorSample latest_{};
    bool has_fix_ = false;
};

} // namespace v2v_esp32
