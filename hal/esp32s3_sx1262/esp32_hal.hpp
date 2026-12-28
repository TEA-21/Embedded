#pragma once

#include "crypto_atecc_mbedtls.hpp"
#include "gnss_uart.hpp"
#include "hal_interface.hpp"
#include "imu_baro_i2c.hpp"
#include "sx1262_driver.hpp"

#include <cstdint>

namespace v2v_esp32 {

struct Esp32HalContext {
    Sx1262Driver radio;
    GnssUartParser gnss;
    ImuBaroI2cDriver imu_baro;
    CryptoAteccMbedtls crypto;

    uint32_t alert_count = 0;
    v2v::AlertLevel last_alert_level = v2v::AlertLevel::None;
    uint32_t last_alert_peer = 0;
    float last_alert_tcpa = 0.0f;
    float last_alert_dcpa = 0.0f;

    void reset() {
        radio = Sx1262Driver{};
        gnss.reset();
        imu_baro = ImuBaroI2cDriver{};
        crypto.reset();
        alert_count = 0;
        last_alert_level = v2v::AlertLevel::None;
        last_alert_peer = 0;
        last_alert_tcpa = 0.0f;
        last_alert_dcpa = 0.0f;
    }
};

void esp32_hal_bind(Esp32HalContext* ctx, v2v::V2VHalOps* out_ops);

} // namespace v2v_esp32
