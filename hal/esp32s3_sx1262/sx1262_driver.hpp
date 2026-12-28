#pragma once

#include "driver/spi_master.h"
#include <cstdint>

namespace v2v_esp32 {

// SX1262 opcodes
constexpr uint8_t kCmdSetStandby = 0x80;
constexpr uint8_t kCmdSetPacketType = 0x8A;
constexpr uint8_t kCmdSetRfFrequency = 0x86;
constexpr uint8_t kCmdSetPaConfig = 0x95;
constexpr uint8_t kCmdSetTxParams = 0x8E;
constexpr uint8_t kCmdSetBufferBaseAddress = 0x8F;
constexpr uint8_t kCmdSetModulationParams = 0x8B;
constexpr uint8_t kCmdSetPacketParams = 0x8C;
constexpr uint8_t kCmdSetDioIrqParams = 0x08;
constexpr uint8_t kCmdWriteBuffer = 0x0E;
constexpr uint8_t kCmdReadBuffer = 0x1E;
constexpr uint8_t kCmdGetIrqStatus = 0x12;
constexpr uint8_t kCmdClearIrqStatus = 0x02;
constexpr uint8_t kCmdGetRssiInst = 0x15;
constexpr uint8_t kCmdSetTx = 0x83;
constexpr uint8_t kCmdSetRx = 0x82;

constexpr uint16_t kIrqTxDone = 0x0001;
constexpr uint16_t kIrqRxDone = 0x0002;
constexpr uint16_t kIrqCrcErr = 0x0040;

constexpr uint32_t kDefaultFreqHz = 866000000U; // 865-867 MHz band center
constexpr uint32_t kDefaultBitrateBps = 300000U; // 300 kbps GFSK
constexpr int16_t kDefaultCcaThreshDbm = -85;
constexpr uint16_t kV2vFrameLen = 108U;

class Sx1262Driver {
public:
    bool init(spi_device_handle_t spi, uint32_t freq_hz = kDefaultFreqHz,
              uint32_t bitrate_bps = kDefaultBitrateBps);
    bool set_tx_power_dbm(int8_t tx_power_dbm);
    bool read_rssi_inst_dbm(int16_t* out_rssi_dbm);
    bool is_channel_clear(int16_t cca_thresh_dbm = kDefaultCcaThreshDbm);
    bool transmit_frame(const uint8_t* data, uint16_t len, int8_t tx_power_dbm);
    bool transmit_frame_lbt(const uint8_t* data, uint16_t len, int8_t tx_power_dbm,
                            int16_t cca_thresh_dbm = kDefaultCcaThreshDbm,
                            uint8_t max_attempts = 3,
                            void (*backoff_fn)(void*, uint32_t) = nullptr,
                            void* backoff_ctx = nullptr);
    bool start_rx();
    bool read_rx_frame(uint8_t out_data[kV2vFrameLen], uint16_t* out_len);
    bool handle_dio1_irq(uint16_t* out_irq_status);
    int8_t last_tx_power_dbm() const { return last_tx_power_dbm_; }

private:
    bool write_cmd(const uint8_t* tx, uint8_t* rx, size_t len_bytes);

    spi_device_handle_t spi_ = nullptr;
    int8_t last_tx_power_dbm_ = 22;
    bool initialized_ = false;
};

} // namespace v2v_esp32
