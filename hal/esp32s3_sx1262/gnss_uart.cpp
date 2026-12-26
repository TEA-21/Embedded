#include "gnss_uart.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace v2v_esp32 {

namespace {

int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

bool verify_nmea_checksum(const char* line, size_t len) {
    if (len < 4 || line[0] != '$') return false;
    size_t star = 0;
    for (size_t i = 1; i < len; ++i) {
        if (line[i] == '*') {
            star = i;
            break;
        }
    }
    if (star == 0 || star + 2 >= len) return false;
    uint8_t calc = 0;
    for (size_t i = 1; i < star; ++i) {
        calc ^= static_cast<uint8_t>(line[i]);
    }
    int hi = hex_val(line[star + 1]);
    int lo = hex_val(line[star + 2]);
    if (hi < 0 || lo < 0) return false;
    return calc == static_cast<uint8_t>((hi << 4) | lo);
}

int split_fields(char* buf, char* out_fields[], int max_fields) {
    int count = 0;
    out_fields[count++] = buf;
    for (char* p = buf; *p && count < max_fields; ++p) {
        if (*p == ',' || *p == '*') {
            bool stop = (*p == '*');
            *p = '\0';
            if (stop) break;
            out_fields[count++] = p + 1;
        }
    }
    return count;
}

int32_t parse_nmea_coord_e7(const char* field, char hemi) {
    if (!field || !field[0]) return 0;
    double raw = std::strtod(field, nullptr);
    int deg = static_cast<int>(raw / 100.0);
    double min = raw - static_cast<double>(deg) * 100.0;
    double decimal = static_cast<double>(deg) + min / 60.0;
    if (hemi == 'S' || hemi == 'W') decimal = -decimal;
    return static_cast<int32_t>(std::llround(decimal * 1e7));
}

int32_t read_le_i32(const uint8_t* p) {
    uint32_t v = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                 (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
    return static_cast<int32_t>(v);
}

uint32_t read_le_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

uint16_t read_le_u16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

} // namespace

void GnssUartParser::reset() {
    state_ = State::Idle;
    nmea_len_ = 0;
    ubx_len_ = 0;
    ubx_expected_payload_ = 0;
    latest_ = v2v::VectorSample{};
    has_fix_ = false;
}

bool GnssUartParser::parse_nmea_line(const char* line, size_t len) {
    if (!verify_nmea_checksum(line, len)) {
        return false;
    }
    char work[128]{};
    size_t copy_n = len < sizeof(work) - 1 ? len : sizeof(work) - 1;
    std::memcpy(work, line, copy_n);
    work[copy_n] = '\0';

    char* f[20]{};
    int nf = split_fields(work, f, 20);
    if (nf < 10) return false;

    if (std::strcmp(f[0], "$GNRMC") == 0 || std::strcmp(f[0], "$GPRMC") == 0) {
        if (f[2][0] != 'A') {
            latest_.gnss_valid = false;
            return false;
        }
        latest_.lat_e7 = parse_nmea_coord_e7(f[3], f[4][0]);
        latest_.lon_e7 = parse_nmea_coord_e7(f[5], f[6][0]);
        double sog_mps = std::strtod(f[7], nullptr) * 0.514444;
        double cog_deg = std::strtod(f[8], nullptr);
        // Convert navigation bearing (0=N, CW+) to ENU heading (0=E, CCW+)
        double theta_enu = (90.0 - cog_deg) * (3.14159265358979323846 / 180.0);
        latest_.gnss_vx_cms = static_cast<int16_t>(std::llround(sog_mps * std::cos(theta_enu) * 100.0));
        latest_.gnss_vy_cms = static_cast<int16_t>(std::llround(sog_mps * std::sin(theta_enu) * 100.0));
        latest_.gnss_valid = true;
        has_fix_ = true;
        return true;
    }

    if (std::strcmp(f[0], "$GNGGA") == 0 || std::strcmp(f[0], "$GPGGA") == 0) {
        int fix_q = std::atoi(f[6]);
        if (fix_q <= 0) {
            latest_.gnss_valid = false;
            return false;
        }
        latest_.lat_e7 = parse_nmea_coord_e7(f[2], f[3][0]);
        latest_.lon_e7 = parse_nmea_coord_e7(f[4], f[5][0]);
        double hdop = std::strtod(f[8], nullptr);
        latest_.hdop_cm = static_cast<uint16_t>(std::llround(hdop * 100.0));
        latest_.alt_cm = static_cast<int32_t>(std::llround(std::strtod(f[9], nullptr) * 100.0));
        latest_.gnss_valid = true;
        has_fix_ = true;
        return true;
    }
    return false;
}

bool GnssUartParser::parse_ubx_nav_pvt(const uint8_t* p, size_t len) {
    if (len < 92) return false;
    uint32_t iTOW = read_le_u32(p + 0);
    uint8_t fix_type = p[20];
    int32_t lon = read_le_i32(p + 24);
    int32_t lat = read_le_i32(p + 28);
    int32_t h_msl_mm = read_le_i32(p + 36);
    int32_t vel_n_mms = read_le_i32(p + 48);
    int32_t vel_e_mms = read_le_i32(p + 52);
    uint16_t pdop_e2 = read_le_u16(p + 76);

    latest_.timestamp_ms = iTOW;
    latest_.lon_e7 = lon;
    latest_.lat_e7 = lat;
    latest_.alt_cm = h_msl_mm / 10;
    latest_.gnss_vx_cms = static_cast<int16_t>(vel_e_mms / 10); // East
    latest_.gnss_vy_cms = static_cast<int16_t>(vel_n_mms / 10); // North
    latest_.hdop_cm = pdop_e2;
    latest_.vdop_cm = pdop_e2;
    latest_.gnss_valid = (fix_type >= 3);
    has_fix_ = latest_.gnss_valid;
    return latest_.gnss_valid;
}

bool GnssUartParser::feed_byte(uint8_t b, v2v::VectorSample* out_sample) {
    switch (state_) {
    case State::Idle:
        if (b == '$') {
            state_ = State::Nmea;
            nmea_len_ = 0;
            nmea_buf_[nmea_len_++] = static_cast<char>(b);
        } else if (b == 0xB5) {
            state_ = State::UbxSync2;
        }
        return false;

    case State::Nmea:
        if (b == '\r' || b == '\n') {
            if (nmea_len_ > 0) {
                bool ok = parse_nmea_line(nmea_buf_, nmea_len_);
                state_ = State::Idle;
                nmea_len_ = 0;
                if (ok && out_sample) *out_sample = latest_;
                return ok;
            }
            state_ = State::Idle;
            return false;
        }
        if (nmea_len_ + 1 < sizeof(nmea_buf_)) {
            nmea_buf_[nmea_len_++] = static_cast<char>(b);
        } else {
            state_ = State::Idle;
            nmea_len_ = 0;
        }
        return false;

    case State::UbxSync2:
        if (b == 0x62) {
            state_ = State::UbxBody;
            ubx_len_ = 0;
            ubx_expected_payload_ = 0;
        } else {
            state_ = State::Idle;
        }
        return false;

    case State::UbxBody:
        if (ubx_len_ < sizeof(ubx_buf_)) {
            ubx_buf_[ubx_len_++] = b;
        } else {
            state_ = State::Idle;
            return false;
        }
        if (ubx_len_ == 4) {
            ubx_expected_payload_ = read_le_u16(ubx_buf_ + 2);
            if (ubx_expected_payload_ > 92) {
                state_ = State::Idle;
                return false;
            }
        }
        if (ubx_len_ >= 4 && ubx_len_ == static_cast<size_t>(4 + ubx_expected_payload_ + 2)) {
            uint8_t ck_a = 0, ck_b = 0;
            for (size_t i = 0; i < static_cast<size_t>(4 + ubx_expected_payload_); ++i) {
                ck_a = static_cast<uint8_t>(ck_a + ubx_buf_[i]);
                ck_b = static_cast<uint8_t>(ck_b + ck_a);
            }
            bool ok = false;
            if (ck_a == ubx_buf_[4 + ubx_expected_payload_] &&
                ck_b == ubx_buf_[5 + ubx_expected_payload_] &&
                ubx_buf_[0] == 0x01 && ubx_buf_[1] == 0x07) {
                ok = parse_ubx_nav_pvt(ubx_buf_ + 4, ubx_expected_payload_);
                if (ok && out_sample) *out_sample = latest_;
            }
            state_ = State::Idle;
            ubx_len_ = 0;
            return ok;
        }
        return false;
    }
    return false;
}

bool GnssUartParser::feed_bytes(const uint8_t* data, size_t len, v2v::VectorSample* out_sample) {
    bool updated = false;
    for (size_t i = 0; i < len; ++i) {
        if (feed_byte(data[i], out_sample)) {
            updated = true;
        }
    }
    return updated;
}

bool GnssUartParser::poll_uart(uart_port_t uart_num, v2v::VectorSample* out_sample) {
    uint8_t tmp[64]{};
    int n = uart_read_bytes(uart_num, tmp, sizeof(tmp), 0);
    if (n <= 0) {
        return false;
    }
    return feed_bytes(tmp, static_cast<size_t>(n), out_sample);
}

} // namespace v2v_esp32
