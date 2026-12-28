#include "sx1262_driver.hpp"

#include <cstring>

namespace v2v_esp32 {

namespace {

int8_t clamp_power_dbm(int8_t dbm) {
    if (dbm > 22) return 22;
    if (dbm < -9) return -9;
    return dbm;
}

uint32_t freq_to_pll(uint32_t freq_hz) {
    // SX1262: rfFreq = freq_hz * 2^25 / 32e6
    return static_cast<uint32_t>((static_cast<uint64_t>(freq_hz) * (1ULL << 25)) / 32000000ULL);
}

uint32_t bitrate_to_br(uint32_t bitrate_bps) {
    // SX1262 GFSK: br = 32 * 32e6 / bitrate_bps
    if (bitrate_bps == 0) bitrate_bps = kDefaultBitrateBps;
    return static_cast<uint32_t>((32ULL * 32000000ULL) / bitrate_bps);
}

} // namespace

bool Sx1262Driver::write_cmd(const uint8_t* tx, uint8_t* rx, size_t len_bytes) {
    if (!spi_ || len_bytes == 0) {
        return false;
    }
    spi_transaction_t t{};
    t.length = len_bytes * 8U;
    t.rxlength = rx ? (len_bytes * 8U) : 0U;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    return spi_device_transmit(spi_, &t) == ESP_OK;
}

bool Sx1262Driver::init(spi_device_handle_t spi, uint32_t freq_hz, uint32_t bitrate_bps) {
    spi_ = spi;
    initialized_ = false;
    if (!spi_) {
        return false;
    }

    // 1. Standby RC
    const uint8_t standby[] = {kCmdSetStandby, 0x00};
    if (!write_cmd(standby, nullptr, sizeof(standby))) return false;

    // 2. Packet type GFSK (0x00)
    const uint8_t pkt_type[] = {kCmdSetPacketType, 0x00};
    if (!write_cmd(pkt_type, nullptr, sizeof(pkt_type))) return false;

    // 3. RF Frequency (866 MHz default)
    const uint32_t pll = freq_to_pll(freq_hz);
    const uint8_t rf_freq[] = {
        kCmdSetRfFrequency,
        static_cast<uint8_t>((pll >> 24) & 0xFF),
        static_cast<uint8_t>((pll >> 16) & 0xFF),
        static_cast<uint8_t>((pll >> 8) & 0xFF),
        static_cast<uint8_t>(pll & 0xFF),
    };
    if (!write_cmd(rf_freq, nullptr, sizeof(rf_freq))) return false;

    // 4. PA config for +22 dBm SX1262
    const uint8_t pa_cfg[] = {kCmdSetPaConfig, 0x04, 0x07, 0x00, 0x01};
    if (!write_cmd(pa_cfg, nullptr, sizeof(pa_cfg))) return false;

    // 5. Modulation params: GFSK, BT=0.5 (0x09), RX BW=467kHz (0x09), fdev=75kHz (>=250kbps) or 100kHz
    const uint32_t eff_br = (bitrate_bps == 0) ? kDefaultBitrateBps : bitrate_bps;
    const uint32_t fdev_hz = (eff_br >= 250000U) ? 75000U : 100000U;
    const uint32_t br = bitrate_to_br(eff_br);
    const uint32_t fdev = freq_to_pll(fdev_hz);
    const uint8_t mod_params[] = {
        kCmdSetModulationParams,
        static_cast<uint8_t>((br >> 16) & 0xFF),
        static_cast<uint8_t>((br >> 8) & 0xFF),
        static_cast<uint8_t>(br & 0xFF),
        0x09, // BT 0.5 Gaussian
        0x09, // RX bandwidth
        static_cast<uint8_t>((fdev >> 16) & 0xFF),
        static_cast<uint8_t>((fdev >> 8) & 0xFF),
        static_cast<uint8_t>(fdev & 0xFF),
    };
    if (!write_cmd(mod_params, nullptr, sizeof(mod_params))) return false;

    // 6. Packet params: 32-bit preamble, fixed 108B length, CRC off (signed frame), no whitening
    const uint8_t pkt_params[] = {
        kCmdSetPacketParams,
        0x00, 0x20, // preamble len = 32 bits
        0x04,       // detector len = 8 bits
        0x20,       // sync word len = 32 bits
        0x00,       // addr comp disabled
        0x00,       // fixed length packet
        static_cast<uint8_t>(kV2vFrameLen),
        0x02,       // CRC 2-byte
        0x00,       // whitening off
    };
    if (!write_cmd(pkt_params, nullptr, sizeof(pkt_params))) return false;

    // 7. FIFO base addresses: TX=0x00, RX=0x80
    const uint8_t buf_base[] = {kCmdSetBufferBaseAddress, 0x00, 0x80};
    if (!write_cmd(buf_base, nullptr, sizeof(buf_base))) return false;

    // 8. DIO1 IRQ mask: TxDone | RxDone | CrcErr
    const uint16_t mask = static_cast<uint16_t>(kIrqTxDone | kIrqRxDone | kIrqCrcErr);
    const uint8_t dio_irq[] = {
        kCmdSetDioIrqParams,
        static_cast<uint8_t>((mask >> 8) & 0xFF), static_cast<uint8_t>(mask & 0xFF),
        static_cast<uint8_t>((mask >> 8) & 0xFF), static_cast<uint8_t>(mask & 0xFF),
        0x00, 0x00,
        0x00, 0x00,
    };
    if (!write_cmd(dio_irq, nullptr, sizeof(dio_irq))) return false;

    initialized_ = true;
    return set_tx_power_dbm(22);
}

bool Sx1262Driver::set_tx_power_dbm(int8_t tx_power_dbm) {
    if (!initialized_) {
        return false;
    }
    const int8_t clamped = clamp_power_dbm(tx_power_dbm);
    const uint8_t tx_params[] = {kCmdSetTxParams, static_cast<uint8_t>(clamped), 0x04}; // 200us ramp
    if (!write_cmd(tx_params, nullptr, sizeof(tx_params))) {
        return false;
    }
    last_tx_power_dbm_ = clamped;
    return true;
}

bool Sx1262Driver::read_rssi_inst_dbm(int16_t* out_rssi_dbm) {
    if (!initialized_ || !out_rssi_dbm) {
        return false;
    }
    const uint8_t tx[] = {kCmdGetRssiInst, 0x00, 0x00};
    uint8_t rx[3]{};
    if (!write_cmd(tx, rx, sizeof(tx))) {
        return false;
    }
    *out_rssi_dbm = static_cast<int16_t>(-static_cast<int16_t>(rx[2]) / 2);
    return true;
}

bool Sx1262Driver::is_channel_clear(int16_t cca_thresh_dbm) {
    int16_t rssi_dbm = 0;
    if (!read_rssi_inst_dbm(&rssi_dbm)) {
        return false;
    }
    return rssi_dbm < cca_thresh_dbm;
}

bool Sx1262Driver::transmit_frame(const uint8_t* data, uint16_t len, int8_t tx_power_dbm) {
    if (!initialized_ || !data || len != kV2vFrameLen) {
        return false;
    }
    if (tx_power_dbm != last_tx_power_dbm_) {
        if (!set_tx_power_dbm(tx_power_dbm)) {
            return false;
        }
    }
    uint8_t wr_buf[2 + kV2vFrameLen]{};
    wr_buf[0] = kCmdWriteBuffer;
    wr_buf[1] = 0x00; // TX base offset
    std::memcpy(wr_buf + 2, data, len);
    if (!write_cmd(wr_buf, nullptr, sizeof(wr_buf))) {
        return false;
    }
    // SetTx with timeout 0 (no timeout / single TX)
    const uint8_t set_tx[] = {kCmdSetTx, 0x00, 0x00, 0x00};
    return write_cmd(set_tx, nullptr, sizeof(set_tx));
}

bool Sx1262Driver::transmit_frame_lbt(const uint8_t* data, uint16_t len, int8_t tx_power_dbm,
                                      int16_t cca_thresh_dbm, uint8_t max_attempts,
                                      void (*backoff_fn)(void*, uint32_t), void* backoff_ctx) {
    if (!initialized_ || !data || len != kV2vFrameLen || max_attempts == 0) {
        return false;
    }
    for (uint8_t attempt = 0; attempt < max_attempts; ++attempt) {
        if (is_channel_clear(cca_thresh_dbm)) {
            return transmit_frame(data, len, tx_power_dbm);
        }
        if (static_cast<uint8_t>(attempt + 1U) < max_attempts && backoff_fn) {
            backoff_fn(backoff_ctx, 1U + (attempt % 4U));
        }
    }
    return false;
}

bool Sx1262Driver::start_rx() {
    if (!initialized_) {
        return false;
    }
    const uint8_t set_rx[] = {kCmdSetRx, 0xFF, 0xFF, 0xFF}; // continuous RX
    return write_cmd(set_rx, nullptr, sizeof(set_rx));
}

bool Sx1262Driver::read_rx_frame(uint8_t out_data[kV2vFrameLen], uint16_t* out_len) {
    if (!initialized_ || !out_data) {
        return false;
    }
    uint8_t tx_buf[3 + kV2vFrameLen]{};
    uint8_t rx_buf[3 + kV2vFrameLen]{};
    tx_buf[0] = kCmdReadBuffer;
    tx_buf[1] = 0x80; // RX base offset
    tx_buf[2] = 0x00; // NOP status byte
    if (!write_cmd(tx_buf, rx_buf, sizeof(tx_buf))) {
        return false;
    }
    std::memcpy(out_data, rx_buf + 3, kV2vFrameLen);
    if (out_len) {
        *out_len = kV2vFrameLen;
    }
    return true;
}

bool Sx1262Driver::handle_dio1_irq(uint16_t* out_irq_status) {
    if (!initialized_) {
        return false;
    }
    const uint8_t get_irq[] = {kCmdGetIrqStatus, 0x00, 0x00, 0x00};
    uint8_t rx_irq[4]{};
    if (!write_cmd(get_irq, rx_irq, sizeof(get_irq))) {
        return false;
    }
    const uint16_t status = static_cast<uint16_t>((rx_irq[2] << 8) | rx_irq[3]);
    if (out_irq_status) {
        *out_irq_status = status;
    }
    const uint8_t clr_irq[] = {
        kCmdClearIrqStatus,
        static_cast<uint8_t>((status >> 8) & 0xFF),
        static_cast<uint8_t>(status & 0xFF),
    };
    return write_cmd(clr_irq, nullptr, sizeof(clr_irq));
}

} // namespace v2v_esp32
