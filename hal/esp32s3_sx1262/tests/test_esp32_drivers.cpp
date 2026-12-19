#include "esp32_hal.hpp"
#include "esp_timer.h"
#include "v2v_engine.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

struct MockSpiLog {
    uint8_t opcodes[32]{};
    int count = 0;
    uint8_t last_tx_frame[108]{};
    uint8_t rx_frame[108]{};
    uint16_t irq_status = v2v_esp32::kIrqRxDone;
    int8_t last_tx_power = 0;
};

int mock_spi_xfer(void* ctx, const uint8_t* tx, uint8_t* rx, size_t len) {
    auto* log = static_cast<MockSpiLog*>(ctx);
    if (!tx || len == 0) return ESP_FAIL;
    if (log->count < 32) {
        log->opcodes[log->count++] = tx[0];
    }
    if (tx[0] == v2v_esp32::kCmdSetTxParams && len >= 2) {
        log->last_tx_power = static_cast<int8_t>(tx[1]);
    } else if (tx[0] == v2v_esp32::kCmdWriteBuffer && len >= 110) {
        std::memcpy(log->last_tx_frame, tx + 2, 108);
    } else if (tx[0] == v2v_esp32::kCmdReadBuffer && rx && len >= 111) {
        std::memcpy(rx + 3, log->rx_frame, 108);
    } else if (tx[0] == v2v_esp32::kCmdGetIrqStatus && rx && len >= 4) {
        rx[2] = static_cast<uint8_t>((log->irq_status >> 8) & 0xFF);
        rx[3] = static_cast<uint8_t>(log->irq_status & 0xFF);
    }
    return ESP_OK;
}

struct MockI2cImu {
    uint8_t reg_vals[6]{0x40, 0x00, 0x00, 0x00, 0x00, 0x83}; // 1g accel_long, 0 accel_z, ~1 deg/s yaw
};

int mock_i2c_write_ok(void*, const uint8_t*, size_t) {
    return ESP_OK;
}

int mock_imu_wr_rd(void* ctx, const uint8_t*, size_t, uint8_t* rd, size_t rd_len) {
    auto* imu = static_cast<MockI2cImu*>(ctx);
    if (rd_len != 6) return ESP_FAIL;
    std::memcpy(rd, imu->reg_vals, 6);
    return ESP_OK;
}

int mock_baro_wr_rd(void*, const uint8_t*, size_t, uint8_t* rd, size_t rd_len) {
    if (rd_len != 4) return ESP_FAIL;
    // Sea level ~101325 Pa = 0x00018BCD
    rd[0] = 0x00; rd[1] = 0x01; rd[2] = 0x8B; rd[3] = 0xCD;
    return ESP_OK;
}

void write_le_u32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}

void write_le_u16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

void test_sx1262_sequence() {
    MockSpiLog log{};
    spi_device_handle_t_impl dev{&log, &mock_spi_xfer};
    v2v_esp32::Sx1262Driver drv;
    assert(drv.init(&dev, 866000000U, 200000U));
    assert(log.count == 9);
    assert(log.opcodes[0] == v2v_esp32::kCmdSetStandby);
    assert(log.opcodes[1] == v2v_esp32::kCmdSetPacketType);
    assert(log.opcodes[2] == v2v_esp32::kCmdSetRfFrequency);
    assert(log.opcodes[3] == v2v_esp32::kCmdSetPaConfig);
    assert(log.opcodes[4] == v2v_esp32::kCmdSetModulationParams);
    assert(log.opcodes[5] == v2v_esp32::kCmdSetPacketParams);
    assert(log.opcodes[6] == v2v_esp32::kCmdSetBufferBaseAddress);
    assert(log.opcodes[7] == v2v_esp32::kCmdSetDioIrqParams);
    assert(log.opcodes[8] == v2v_esp32::kCmdSetTxParams);
    assert(log.last_tx_power == 22);

    uint8_t tx_frame[108]{};
    tx_frame[0] = 0x01;
    tx_frame[107] = 0xA5;
    assert(drv.transmit_frame(tx_frame, 108, 14));
    assert(log.last_tx_power == 14);
    assert(log.last_tx_frame[0] == 0x01 && log.last_tx_frame[107] == 0xA5);

    std::memcpy(log.rx_frame, tx_frame, 108);
    uint8_t rx_out[108]{};
    uint16_t rx_len = 0;
    assert(drv.read_rx_frame(rx_out, &rx_len));
    assert(rx_len == 108 && rx_out[107] == 0xA5);

    uint16_t irq = 0;
    assert(drv.handle_dio1_irq(&irq));
    assert(irq == v2v_esp32::kIrqRxDone);
}

void test_gnss_nmea_and_ubx() {
    v2v_esp32::GnssUartParser parser;
    parser.reset();
    v2v::VectorSample s{};

    // Valid $GNRMC with computed XOR checksum
    const char* body = "GNRMC,120000.00,A,1258.2960,N,07735.6760,E,19.4384,90.0,191226,,,A";
    uint8_t ck = 0;
    for (size_t i = 0; body[i]; ++i) ck ^= static_cast<uint8_t>(body[i]);
    char line[128]{};
    int len = std::snprintf(line, sizeof(line), "$%s*%02X\r\n", body, ck);
    assert(len > 0);
    assert(parser.feed_bytes(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(len), &s));
    assert(s.gnss_valid);
    assert(std::abs(s.lat_e7 - 129716000) < 100);
    assert(std::abs(s.lon_e7 - 775946000) < 100);
    assert(std::abs(s.gnss_vx_cms - 1000) < 20); // 19.4384 kn ~ 10 m/s East

    // Bad checksum must be rejected
    char bad_line[128]{};
    int blen = std::snprintf(bad_line, sizeof(bad_line), "$%s*%02X\r\n", body, ck ^ 0xFF);
    assert(!parser.feed_bytes(reinterpret_cast<const uint8_t*>(bad_line), static_cast<size_t>(blen), &s));

    // Valid UBX NAV-PVT (92-byte payload)
    uint8_t ubx[100]{};
    ubx[0] = 0xB5; ubx[1] = 0x62; ubx[2] = 0x01; ubx[3] = 0x07;
    write_le_u16(ubx + 4, 92);
    uint8_t* p = ubx + 6;
    write_le_u32(p + 0, 54321U);         // iTOW
    p[20] = 3;                           // 3D fix
    write_le_u32(p + 24, 775946000U);    // lon
    write_le_u32(p + 28, 129716000U);    // lat
    write_le_u32(p + 36, 920000U);       // hMSL mm
    write_le_u32(p + 48, 2000U);         // velN mm/s
    write_le_u32(p + 52, 15000U);        // velE mm/s
    write_le_u16(p + 76, 110);           // pDOP * 100
    uint8_t ck_a = 0, ck_b = 0;
    for (int i = 2; i < 98; ++i) {
        ck_a = static_cast<uint8_t>(ck_a + ubx[i]);
        ck_b = static_cast<uint8_t>(ck_b + ck_a);
    }
    ubx[98] = ck_a;
    ubx[99] = ck_b;
    assert(parser.feed_bytes(ubx, sizeof(ubx), &s));
    assert(s.timestamp_ms == 54321U);
    assert(s.gnss_vx_cms == 1500);
    assert(s.gnss_vy_cms == 200);
    assert(s.alt_cm == 92000);
    assert(s.hdop_cm == 110);
}

void test_imu_baro_and_crypto_hal() {
    MockI2cImu imu_ctx{};
    i2c_master_dev_handle_t_impl imu_dev{&imu_ctx, &mock_i2c_write_ok, &mock_imu_wr_rd};
    i2c_master_dev_handle_t_impl baro_dev{nullptr, &mock_i2c_write_ok, &mock_baro_wr_rd};

    v2v_esp32::Esp32HalContext ctx{};
    assert(ctx.imu_baro.init(&imu_dev, &baro_dev));
    v2v::VectorSample s{};
    assert(ctx.imu_baro.sample_into(&s));
    assert(s.baro_valid);
    assert(std::abs(s.accel_long_cms2 - 981) <= 2);
    assert(std::abs(s.baro_alt_cm) <= 5);

    assert(ctx.crypto.init(v2v_esp32::CryptoBackend::MbedTls));
    v2v::V2VPacket pkt{};
    pkt.version_flags = v2v::pack_version_flags(1, false, true);
    pkt.pseudonym_id = 0x12345678U;
    pkt.seq_num = 7;
    pkt.timestamp_ms = 10000U;
    assert(ctx.crypto.sign_packet(pkt.pseudonym_id, &pkt));
    assert(ctx.crypto.verify_packet(&pkt));
    // Clearing TTL relay bit 5 must keep signature valid
    pkt.version_flags &= static_cast<uint8_t>(~v2v::kFlagTtlRelay);
    assert(ctx.crypto.verify_packet(&pkt));
    // Mutating payload byte must fail verify
    pkt.seq_num = 8;
    assert(!ctx.crypto.verify_packet(&pkt));

    // Bind into v2v::V2VEngine
    mock_esp_timer_set_time_us(12345000LL);
    v2v::V2VHalOps ops{};
    v2v_esp32::esp32_hal_bind(&ctx, &ops);
    assert(ops.now_ms(ops.user_ctx) == 12345U);
    v2v::V2VEngine engine;
    engine.init(0xAABBCCDDU, v2v::V2VConfig{}, ops);
}

} // namespace

int main() {
    test_sx1262_sequence();
    test_gnss_nmea_and_ubx();
    test_imu_baro_and_crypto_hal();
    std::printf("ALL_TEST_ESP32_HAL_PASSED\n");
    return 0;
}
