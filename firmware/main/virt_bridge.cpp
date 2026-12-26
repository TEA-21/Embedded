#include "virt_bridge.hpp"

#include "driver/uart.h"
#include "esp32_hal.hpp"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "v2v_engine.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

constexpr uart_port_t kBridgeUart = UART_NUM_0;
constexpr size_t kMaxLineLen = 512;
constexpr size_t kMaxPayloadLen = 256;

constexpr uint8_t kMsgInit = 0x00;
constexpr uint8_t kMsgReady = 0x01;
constexpr uint8_t kMsgRegPeer = 0x02;
constexpr uint8_t kMsgStep = 0x03;
constexpr uint8_t kMsgRxFrame = 0x04;
constexpr uint8_t kMsgTxFrame = 0x05;
constexpr uint8_t kMsgAlert = 0x06;
constexpr uint8_t kMsgStatsReq = 0x07;
constexpr uint8_t kMsgStatsResp = 0x08;
constexpr uint8_t kMsgAck = 0x09;

v2v_esp32::Esp32HalContext g_ctx{};
v2v::V2VHalOps g_ops{};
v2v::V2VEngine g_engine{};
uint32_t g_bridge_now_ms = 0;
bool g_initialized = false;

char g_rx_line[kMaxLineLen]{};
uint8_t g_rx_payload[kMaxPayloadLen]{};
char g_tx_line[kMaxLineLen]{};

uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(static_cast<uint16_t>(data[i]) << 8U);
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = static_cast<uint16_t>((crc << 1U) ^ 0x1021U);
            } else {
                crc = static_cast<uint16_t>(crc << 1U);
            }
        }
    }
    return crc;
}

int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    return -1;
}

bool decode_hex(const char* hex, size_t byte_len, uint8_t* out) {
    for (size_t i = 0; i < byte_len; ++i) {
        int hi = hex_nibble(hex[2 * i]);
        int lo = hex_nibble(hex[2 * i + 1]);
        if (hi < 0 || lo < 0) return false;
        out[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    return true;
}

void write_hex_byte(char* dst, uint8_t v) {
    static constexpr char kHex[] = "0123456789ABCDEF";
    dst[0] = kHex[(v >> 4) & 0x0FU];
    dst[1] = kHex[v & 0x0FU];
}

void send_frame(uint8_t msg_type, const uint8_t* payload, size_t payload_len) {
    if (payload_len > kMaxPayloadLen) return;
    // Layout: V2V><TT><LLLL><PAYLOAD>*<CCCC>\n
    size_t pos = 0;
    g_tx_line[pos++] = 'V';
    g_tx_line[pos++] = '2';
    g_tx_line[pos++] = 'V';
    g_tx_line[pos++] = '>';

    const size_t crc_start = pos;
    write_hex_byte(g_tx_line + pos, msg_type);
    pos += 2;
    write_hex_byte(g_tx_line + pos, static_cast<uint8_t>((payload_len >> 8) & 0xFFU));
    pos += 2;
    write_hex_byte(g_tx_line + pos, static_cast<uint8_t>(payload_len & 0xFFU));
    pos += 2;

    for (size_t i = 0; i < payload_len; ++i) {
        write_hex_byte(g_tx_line + pos, payload[i]);
        pos += 2;
    }

    const uint16_t crc = crc16_ccitt(
        reinterpret_cast<const uint8_t*>(g_tx_line + crc_start), pos - crc_start);
    g_tx_line[pos++] = '*';
    write_hex_byte(g_tx_line + pos, static_cast<uint8_t>((crc >> 8) & 0xFFU));
    pos += 2;
    write_hex_byte(g_tx_line + pos, static_cast<uint8_t>(crc & 0xFFU));
    pos += 2;
    g_tx_line[pos++] = '\n';

    uart_write_bytes(kBridgeUart, g_tx_line, pos);
    uart_wait_tx_done(kBridgeUart, pdMS_TO_TICKS(100));
}

void send_ack(bool ok) {
    uint8_t b = ok ? 1U : 0U;
    send_frame(kMsgAck, &b, 1);
}

uint16_t read_le_u16(const uint8_t* p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                                 (static_cast<uint16_t>(p[1]) << 8U));
}

int16_t read_le_i16(const uint8_t* p) {
    return static_cast<int16_t>(read_le_u16(p));
}

uint32_t read_le_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) |
           (static_cast<uint32_t>(p[3]) << 24U);
}

int32_t read_le_i32(const uint8_t* p) {
    return static_cast<int32_t>(read_le_u32(p));
}

void write_le_u32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    p[2] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
    p[3] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
}

void write_le_u64(uint8_t* p, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFU);
    }
}

void write_le_f32(uint8_t* p, float v) {
    uint32_t u = 0;
    std::memcpy(&u, &v, sizeof(u));
    write_le_u32(p, u);
}

uint32_t bridge_now_ms(void* /*ctx*/) {
    return g_bridge_now_ms;
}

bool bridge_radio_tx(void* /*ctx*/, const uint8_t* data, uint16_t len, int8_t tx_power_dbm) {
    if (!data || len != 108) {
        return false;
    }
    uint8_t payload[109]{};
    payload[0] = static_cast<uint8_t>(tx_power_dbm);
    std::memcpy(payload + 1, data, 108);
    send_frame(kMsgTxFrame, payload, sizeof(payload));
    return true;
}

void handle_message(uint8_t msg_type, const uint8_t* payload, size_t len) {
    switch (msg_type) {
    case kMsgInit: {
        if (len != 4) {
            send_ack(false);
            return;
        }
        const uint32_t node_id = read_le_u32(payload);
        g_ctx = v2v_esp32::Esp32HalContext{};
        v2v_esp32::esp32_hal_bind(&g_ctx, &g_ops);
        g_ops.now_ms = &bridge_now_ms;
        g_ops.radio_tx = &bridge_radio_tx;

        uint8_t pubkey_65[65]{};
        bool ok = g_ctx.crypto.init(v2v_esp32::CryptoBackend::MbedTls) &&
                  g_ctx.crypto.generate_ephemeral_keypair(node_id, pubkey_65);
        if (!ok) {
            send_ack(false);
            return;
        }

        v2v::V2VConfig cfg{};
        g_bridge_now_ms = 0;
        g_engine.init(node_id, cfg, g_ops);
        g_initialized = true;

        uint8_t ready_payload[69]{};
        write_le_u32(ready_payload, node_id);
        std::memcpy(ready_payload + 4, pubkey_65, 65);
        send_frame(kMsgReady, ready_payload, sizeof(ready_payload));
        return;
    }
    case kMsgRegPeer: {
        if (!g_initialized || len != 69) {
            send_ack(false);
            return;
        }
        const uint32_t peer_id = read_le_u32(payload);
        const bool ok = g_ctx.crypto.register_peer_pubkey(peer_id, payload + 4);
        send_ack(ok);
        return;
    }
    case kMsgStep: {
        if (!g_initialized || len != 37) {
            send_ack(false);
            return;
        }
        const uint32_t now_ms = read_le_u32(payload + 0);
        g_bridge_now_ms = now_ms;

        v2v::VectorSample s{};
        s.timestamp_ms = now_ms;
        s.lat_e7 = read_le_i32(payload + 4);
        s.lon_e7 = read_le_i32(payload + 8);
        s.alt_cm = read_le_i32(payload + 12);
        s.baro_alt_cm = read_le_i32(payload + 16);
        s.gnss_vx_cms = read_le_i16(payload + 20);
        s.gnss_vy_cms = read_le_i16(payload + 22);
        s.hdop_cm = read_le_u16(payload + 24);
        s.vdop_cm = read_le_u16(payload + 26);
        s.accel_long_cms2 = read_le_i16(payload + 28);
        s.accel_z_cms2 = read_le_i16(payload + 30);
        s.yaw_rate_mrads = read_le_i16(payload + 32);
        s.gnss_valid = (payload[34] != 0U);
        s.baro_valid = (payload[35] != 0U);
        s.status_flags = payload[36];

        g_engine.step_sensors(s);
        (void)g_engine.poll_tx(now_ms);
        send_ack(true);
        return;
    }
    case kMsgRxFrame: {
        if (!g_initialized || len != 112) {
            send_ack(false);
            return;
        }
        const uint32_t now_ms = read_le_u32(payload + 0);
        g_bridge_now_ms = now_ms;

        v2v::V2VPacket pkt{};
        std::memcpy(&pkt, payload + 4, sizeof(pkt));
        const v2v::RxAlertResult r = g_engine.on_rx(pkt, now_ms);
        if (r.triggered) {
            uint8_t alert_payload[13]{};
            alert_payload[0] = static_cast<uint8_t>(r.level);
            write_le_u32(alert_payload + 1, r.peer_id);
            write_le_f32(alert_payload + 5, r.tcpa_s);
            write_le_f32(alert_payload + 9, r.dcpa_m);
            send_frame(kMsgAlert, alert_payload, sizeof(alert_payload));
        }
        send_ack(true);
        return;
    }
    case kMsgStatsReq: {
        if (!g_initialized || len != 0) {
            send_ack(false);
            return;
        }
        const v2v::EngineStats st = g_engine.stats(g_bridge_now_ms);
        uint8_t resp[28]{};
        write_le_u64(resp + 0, st.ecdsa_calls);
        write_le_u64(resp + 8, st.alerts_count);
        write_le_f32(resp + 16, st.cbr);
        write_le_u32(resp + 20, st.n_active);
        write_le_u32(resp + 24, esp_get_free_heap_size());
        send_frame(kMsgStatsResp, resp, sizeof(resp));
        return;
    }
    default:
        send_ack(false);
        return;
    }
}

void process_line(const char* line, size_t line_len) {
    // Expected: V2V><TT><LLLL><PAYLOAD>*<CCCC>
    if (line_len < 15 || std::memcmp(line, "V2V>", 4) != 0) {
        return;
    }
    const size_t star_pos = line_len - 5;
    if (line[star_pos] != '*') {
        return;
    }

    uint8_t crc_bytes[2]{};
    if (!decode_hex(line + star_pos + 1, 2, crc_bytes)) {
        return;
    }
    const uint16_t rx_crc = static_cast<uint16_t>(
        (static_cast<uint16_t>(crc_bytes[0]) << 8U) | crc_bytes[1]);
    const uint16_t calc_crc = crc16_ccitt(
        reinterpret_cast<const uint8_t*>(line + 4), star_pos - 4);
    if (rx_crc != calc_crc) {
        send_ack(false);
        return;
    }

    uint8_t hdr[3]{};
    if (!decode_hex(line + 4, 3, hdr)) {
        send_ack(false);
        return;
    }
    const uint8_t msg_type = hdr[0];
    const size_t payload_len = static_cast<size_t>(
        (static_cast<uint16_t>(hdr[1]) << 8U) | hdr[2]);
    if (payload_len > kMaxPayloadLen) {
        send_ack(false);
        return;
    }
    const size_t expected_star = 4 + 6 + (payload_len * 2);
    if (star_pos != expected_star) {
        send_ack(false);
        return;
    }
    if (payload_len > 0 && !decode_hex(line + 10, payload_len, g_rx_payload)) {
        send_ack(false);
        return;
    }
    handle_message(msg_type, g_rx_payload, payload_len);
}

} // namespace

namespace v2v_esp32 {

void run_virt_bridge() {
    uart_driver_install(kBridgeUart, 2048, 0, 0, nullptr, 0);
    static constexpr char kBootBanner[] = "V2V_BRIDGE_BOOT\n";
    uart_write_bytes(kBridgeUart, kBootBanner, sizeof(kBootBanner) - 1);
    uart_wait_tx_done(kBridgeUart, pdMS_TO_TICKS(100));

    size_t line_pos = 0;
    uint8_t rx_chunk[64]{};

    while (true) {
        const int n = uart_read_bytes(kBridgeUart, rx_chunk, sizeof(rx_chunk), pdMS_TO_TICKS(50));
        if (n <= 0) {
            continue;
        }
        for (int i = 0; i < n; ++i) {
            const char c = static_cast<char>(rx_chunk[i]);
            if (c == '\r') {
                continue;
            }
            if (c == '\n') {
                g_rx_line[line_pos] = '\0';
                process_line(g_rx_line, line_pos);
                line_pos = 0;
            } else if (line_pos + 1 < kMaxLineLen) {
                g_rx_line[line_pos++] = c;
            } else {
                line_pos = 0;
            }
        }
    }
}

} // namespace v2v_esp32
