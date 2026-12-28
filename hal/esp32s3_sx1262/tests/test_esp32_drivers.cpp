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
    uint8_t last_mod_params[9]{};
    uint8_t last_tx_frame[108]{};
    uint8_t rx_frame[108]{};
    uint16_t irq_status = v2v_esp32::kIrqRxDone;
    int8_t last_tx_power = 0;
    uint8_t rssi_seq[8]{};
    int rssi_seq_len = 0;
    int rssi_seq_idx = 0;
};

int mock_spi_xfer(void* ctx, const uint8_t* tx, uint8_t* rx, size_t len) {
    auto* log = static_cast<MockSpiLog*>(ctx);
    if (!tx || len == 0) return ESP_FAIL;
    if (log->count < 32) {
        log->opcodes[log->count++] = tx[0];
    }
    if (tx[0] == v2v_esp32::kCmdSetModulationParams && len >= 9) {
        std::memcpy(log->last_mod_params, tx, 9);
    } else if (tx[0] == v2v_esp32::kCmdSetTxParams && len >= 2) {
        log->last_tx_power = static_cast<int8_t>(tx[1]);
    } else if (tx[0] == v2v_esp32::kCmdGetRssiInst && rx && len >= 3) {
        uint8_t raw = 190; // default -95 dBm
        if (log->rssi_seq_len > 0) {
            int idx = (log->rssi_seq_idx < log->rssi_seq_len) ? log->rssi_seq_idx : (log->rssi_seq_len - 1);
            raw = log->rssi_seq[idx];
            ++log->rssi_seq_idx;
        }
        rx[2] = raw;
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

struct MockAteccState {
    uint8_t temp_key[32]{};
    uint8_t slot0_pub_xy[64]{};
    uint8_t last_sig[64]{};
    bool corrupt_next_crc = false;
    int tx_count = 0;
    uint8_t last_opcode = 0;
};

int mock_atecc_wr_rd(void* ctx, const uint8_t* wr, size_t wr_len, uint8_t* rd, size_t rd_len) {
    auto* st = static_cast<MockAteccState*>(ctx);
    if (!wr || !rd || wr_len < 8 || rd_len < 4) return ESP_FAIL;
    if (wr[0] != 0x03 || wr[1] != static_cast<uint8_t>(wr_len - 1)) return ESP_FAIL;

    const uint16_t exp_crc = v2v_esp32::atecc_crc16(wr + 1, wr_len - 3);
    const uint16_t wire_crc = static_cast<uint16_t>(wr[wr_len - 2]) |
                              static_cast<uint16_t>(static_cast<uint16_t>(wr[wr_len - 1]) << 8);
    if (exp_crc != wire_crc) return ESP_FAIL;

    const uint8_t opcode = wr[2];
    st->last_opcode = opcode;
    ++st->tx_count;

    size_t payload_len = 0;
    if (opcode == 0x40) { // GENKEY
        if (wr[3] != 0x04 || rd_len != 67) return ESP_FAIL;
        for (size_t i = 0; i < 64; ++i) st->slot0_pub_xy[i] = static_cast<uint8_t>(0x10 + i);
        std::memcpy(rd + 1, st->slot0_pub_xy, 64);
        payload_len = 64;
    } else if (opcode == 0x16) { // NONCE pass-through
        if (wr[3] != 0x03 || wr_len != 40 || rd_len != 4) return ESP_FAIL;
        std::memcpy(st->temp_key, wr + 6, 32);
        rd[1] = 0x00;
        payload_len = 1;
    } else if (opcode == 0x41) { // SIGN
        if (wr[3] != 0x80 || rd_len != 67) return ESP_FAIL;
        for (size_t i = 0; i < 32; ++i) {
            st->last_sig[i] = static_cast<uint8_t>(st->temp_key[i] ^ st->slot0_pub_xy[i]);
            st->last_sig[32 + i] = static_cast<uint8_t>(st->temp_key[i] ^ st->slot0_pub_xy[32 + i]);
        }
        std::memcpy(rd + 1, st->last_sig, 64);
        payload_len = 64;
    } else if (opcode == 0x45) { // VERIFY external
        if (wr[3] != 0x02 || wr_len != 136 || rd_len != 4) return ESP_FAIL;
        const uint8_t* sig = wr + 6;
        const uint8_t* pub_xy = wr + 70;
        bool match = true;
        for (size_t i = 0; i < 32; ++i) {
            uint8_t e0 = static_cast<uint8_t>(st->temp_key[i] ^ pub_xy[i]);
            uint8_t e1 = static_cast<uint8_t>(st->temp_key[i] ^ pub_xy[32 + i]);
            if (sig[i] != e0 || sig[32 + i] != e1) match = false;
        }
        rd[1] = match ? 0x00 : 0x01;
        payload_len = 1;
    } else {
        return ESP_FAIL;
    }

    rd[0] = static_cast<uint8_t>(payload_len + 3);
    uint16_t rcrc = v2v_esp32::atecc_crc16(rd, payload_len + 1);
    if (st->corrupt_next_crc) {
        rcrc ^= 0x00FFU;
        st->corrupt_next_crc = false;
    }
    rd[payload_len + 1] = static_cast<uint8_t>(rcrc & 0xFF);
    rd[payload_len + 2] = static_cast<uint8_t>((rcrc >> 8) & 0xFF);
    return ESP_OK;
}

void test_atecc608c_framing_and_rotation() {
    MockAteccState atecc{};
    i2c_master_dev_handle_t_impl atecc_dev{&atecc, nullptr, &mock_atecc_wr_rd};

    v2v_esp32::CryptoAteccMbedtls hw;
    assert(hw.init(v2v_esp32::CryptoBackend::Atecc608c, &atecc_dev));

    uint8_t pub[65]{};
    assert(hw.generate_ephemeral_keypair(0x11111111U, pub));
    assert(pub[0] == 0x04 && pub[1] == 0x10 && pub[64] == 0x4F);
    assert(atecc.last_opcode == 0x40);

    uint8_t cert_hash[6]{};
    assert(hw.get_local_cert_hash(cert_hash));

    v2v::V2VPacket pkt{};
    pkt.version_flags = v2v::pack_version_flags(1, false, true);
    pkt.pseudonym_id = 0x11111111U;
    pkt.seq_num = 1;
    pkt.timestamp_ms = 20000U;
    assert(hw.sign_packet(pkt.pseudonym_id, &pkt));
    assert(atecc.last_opcode == 0x41);
    assert(hw.verify_packet(&pkt));
    assert(atecc.last_opcode == 0x45);

    // Corrupted signature fails VERIFY
    pkt.signature[0] ^= 0x01;
    assert(!hw.verify_packet(&pkt));
    pkt.signature[0] ^= 0x01;

    // Corrupted response CRC on VERIFY and GENKEY must fail
    atecc.corrupt_next_crc = true;
    assert(!hw.verify_packet(&pkt));
    atecc.corrupt_next_crc = true;
    assert(!hw.generate_ephemeral_keypair(0x33333333U));

    // Unregister rejects peer
    assert(hw.unregister_peer_pubkey(0x11111111U));
    assert(!hw.unregister_peer_pubkey(0x11111111U));
    assert(!hw.verify_packet(&pkt));

    // Host MbedTls mock registry parity + pseudonym rotation
    v2v_esp32::CryptoAteccMbedtls sw;
    assert(sw.init(v2v_esp32::CryptoBackend::MbedTls));
    v2v::V2VPacket old_pkt{};
    old_pkt.version_flags = v2v::pack_version_flags(1, false, false);
    old_pkt.pseudonym_id = 0x44440001U;
    old_pkt.seq_num = 10;
    assert(sw.sign_packet(old_pkt.pseudonym_id, &old_pkt));
    assert(sw.verify_packet(&old_pkt));

    uint8_t new_pub[65]{};
    assert(sw.rotate_local_keypair(0x44440001U, 0x44440002U, new_pub));
    assert(new_pub[0] == 0x04);
    assert(!sw.verify_packet(&old_pkt)); // old ID evicted

    v2v::V2VPacket new_pkt = old_pkt;
    new_pkt.pseudonym_id = 0x44440002U;
    assert(sw.sign_packet(new_pkt.pseudonym_id, &new_pkt));
    assert(sw.verify_packet(&new_pkt));

    // Verify 64-slot peer registry capacity
    uint8_t dummy_pub[65]{};
    dummy_pub[0] = 0x04;
    for (uint32_t i = 0; i < 63; ++i) {
        dummy_pub[1] = static_cast<uint8_t>(i);
        assert(sw.register_peer_pubkey(0x50000000U + i, dummy_pub));
    }
    assert(!sw.register_peer_pubkey(0x60000000U, dummy_pub)); // 65th rejected
}

void test_sx1262_300kbps_and_lbt() {
    MockSpiLog log{};
    spi_device_handle_t_impl dev{&log, &mock_spi_xfer};
    v2v_esp32::Sx1262Driver drv;
    assert(drv.init(&dev, 866000000U, v2v_esp32::kDefaultBitrateBps));
    assert(v2v_esp32::kDefaultBitrateBps == 300000U);
    assert(log.count == 9);
    // br = (32 * 32e6) / 300000 = 3413 = 0x000D55
    assert(log.last_mod_params[1] == 0x00 && log.last_mod_params[2] == 0x0D && log.last_mod_params[3] == 0x55);
    assert(log.last_mod_params[4] == 0x09 && log.last_mod_params[5] == 0x09);
    // fdev = 75000 * 2^25 / 32e6 = 78643 = 0x013333
    const uint32_t fdev_pll = (static_cast<uint32_t>(log.last_mod_params[6]) << 16) |
                              (static_cast<uint32_t>(log.last_mod_params[7]) << 8) |
                              static_cast<uint32_t>(log.last_mod_params[8]);
    assert(fdev_pll == static_cast<uint32_t>((75000ULL * (1ULL << 25)) / 32000000ULL));

    // RSSI conversion check: 180 -> -90 dBm, 140 -> -70 dBm
    log.rssi_seq[0] = 180;
    log.rssi_seq[1] = 140;
    log.rssi_seq_len = 2;
    log.rssi_seq_idx = 0;
    int16_t rssi = 0;
    assert(drv.read_rssi_inst_dbm(&rssi) && rssi == -90);
    assert(drv.read_rssi_inst_dbm(&rssi) && rssi == -70);

    // Immediate clear -> 0 backoffs, TX succeeds
    struct BackoffCounter { int calls = 0; } bc;
    auto backoff_cb = [](void* ctx, uint32_t) { ++static_cast<BackoffCounter*>(ctx)->calls; };
    uint8_t frame[108]{};
    frame[0] = 0x01;
    log.rssi_seq[0] = 190; // -95 dBm < -85 dBm
    log.rssi_seq_len = 1;
    log.rssi_seq_idx = 0;
    log.count = 0;
    bc.calls = 0;
    assert(drv.transmit_frame_lbt(frame, 108, 10, -85, 3, backoff_cb, &bc));
    assert(bc.calls == 0);

    // Busy, busy, clear -> 2 backoffs, TX succeeds on 3rd attempt
    log.rssi_seq[0] = 140; // -70 dBm (busy)
    log.rssi_seq[1] = 150; // -75 dBm (busy)
    log.rssi_seq[2] = 190; // -95 dBm (clear)
    log.rssi_seq_len = 3;
    log.rssi_seq_idx = 0;
    log.count = 0;
    bc.calls = 0;
    assert(drv.transmit_frame_lbt(frame, 108, 10, -85, 3, backoff_cb, &bc));
    assert(bc.calls == 2);

    // All busy -> 2 backoffs, returns false without kCmdSetTx
    log.rssi_seq[0] = 140;
    log.rssi_seq[1] = 140;
    log.rssi_seq[2] = 140;
    log.rssi_seq_len = 3;
    log.rssi_seq_idx = 0;
    log.count = 0;
    bc.calls = 0;
    assert(!drv.transmit_frame_lbt(frame, 108, 10, -85, 3, backoff_cb, &bc));
    assert(bc.calls == 2);
    for (int i = 0; i < log.count; ++i) {
        assert(log.opcodes[i] != v2v_esp32::kCmdSetTx);
    }
}

void test_crypto_64_peer_capacity() {
    v2v_esp32::Esp32HalContext ctx{};
    assert(ctx.crypto.init(v2v_esp32::CryptoBackend::MbedTls));
    assert(ctx.crypto.generate_ephemeral_keypair(0x70000001U));

    // Concurrent MbedTls short-lock helpers round-trip
    uint8_t priv_d[32]{};
    uint8_t pub_65[65]{};
    assert(ctx.crypto.snapshot_local_privkey(priv_d));
    assert(ctx.crypto.lookup_peer_pubkey(0x70000001U, pub_65));
    assert(pub_65[0] == 0x04);

    v2v::V2VPacket pkt{};
    pkt.version_flags = v2v::pack_version_flags(1, false, true);
    pkt.pseudonym_id = 0x70000001U;
    pkt.seq_num = 3;
    assert(ctx.crypto.sign_packet_mbedtls_with_privkey(pkt.pseudonym_id, priv_d, &pkt));
    assert(ctx.crypto.verify_packet_mbedtls_with_pubkey(&pkt, pub_65));

    // Fill remaining 63 slots (total 64)
    uint8_t peer_pub[65]{};
    peer_pub[0] = 0x04;
    for (uint32_t i = 0; i < 63; ++i) {
        peer_pub[1] = static_cast<uint8_t>(i);
        assert(ctx.crypto.register_peer_pubkey(0x71000000U + i, peer_pub));
        assert(ctx.crypto.lookup_peer_pubkey(0x71000000U + i, pub_65));
    }
    assert(!ctx.crypto.register_peer_pubkey(0x72000000U, peer_pub)); // 65th rejected

    // Esp32HalContext::reset() clears state cleanly
    ctx.alert_count = 5;
    ctx.last_alert_level = v2v::AlertLevel::Critical;
    ctx.reset();
    assert(ctx.alert_count == 0);
    assert(ctx.last_alert_level == v2v::AlertLevel::None);
    assert(!ctx.crypto.snapshot_local_privkey(priv_d));
    assert(!ctx.crypto.lookup_peer_pubkey(0x70000001U, pub_65));
}

} // namespace

int main() {
    test_sx1262_sequence();
    test_sx1262_300kbps_and_lbt();
    test_gnss_nmea_and_ubx();
    test_imu_baro_and_crypto_hal();
    test_atecc608c_framing_and_rotation();
    test_crypto_64_peer_capacity();
    std::printf("ALL_TEST_ESP32_HAL_PASSED\n");
    return 0;
}
