#include "imu_baro_i2c.hpp"

#include <cmath>

namespace v2v_esp32 {

namespace {

int16_t read_be_i16(const uint8_t* p) {
    return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

int32_t read_be_i32(const uint8_t* p) {
    uint32_t v = (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
                 (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
    return static_cast<int32_t>(v);
}

} // namespace

bool ImuBaroI2cDriver::init(i2c_master_dev_handle_t imu_dev, i2c_master_dev_handle_t baro_dev) {
    imu_dev_ = imu_dev;
    baro_dev_ = baro_dev;
    if (!imu_dev_ || !baro_dev_) {
        return false;
    }
    const uint8_t imu_wake[] = {0x6B, 0x00}; // PWR_MGMT_1 wake
    const uint8_t baro_cfg[] = {0xF4, 0x2F}; // normal mode oversampling
    return i2c_master_transmit(imu_dev_, imu_wake, sizeof(imu_wake), 10) == ESP_OK &&
           i2c_master_transmit(baro_dev_, baro_cfg, sizeof(baro_cfg), 10) == ESP_OK;
}

bool ImuBaroI2cDriver::read_imu(int16_t* out_accel_long_cms2, int16_t* out_accel_z_cms2,
                                int16_t* out_yaw_rate_mrads) {
    if (!imu_dev_ || !out_accel_long_cms2 || !out_accel_z_cms2 || !out_yaw_rate_mrads) {
        return false;
    }
    const uint8_t reg = 0x3B;
    uint8_t raw[6]{};
    if (i2c_master_transmit_receive(imu_dev_, &reg, 1, raw, sizeof(raw), 10) != ESP_OK) {
        return false;
    }
    // Scale: 16384 LSB/g -> m/s^2 * 100 = cms2; 131 LSB/(deg/s) -> rad/s * 1000 = mrads
    constexpr float kAccelToCms2 = (9.80665f / 16384.0f) * 100.0f;
    constexpr float kGyroToMrads = (3.14159265358979323846f / (180.0f * 131.0f)) * 1000.0f;
    *out_accel_long_cms2 = static_cast<int16_t>(std::llround(read_be_i16(raw + 0) * kAccelToCms2));
    *out_accel_z_cms2 = static_cast<int16_t>(std::llround(read_be_i16(raw + 2) * kAccelToCms2));
    *out_yaw_rate_mrads = static_cast<int16_t>(std::llround(read_be_i16(raw + 4) * kGyroToMrads));
    return true;
}

bool ImuBaroI2cDriver::read_baro_alt_cm(int32_t* out_alt_cm) {
    if (!baro_dev_ || !out_alt_cm) {
        return false;
    }
    const uint8_t reg = 0xF7;
    uint8_t raw[4]{};
    if (i2c_master_transmit_receive(baro_dev_, &reg, 1, raw, sizeof(raw), 10) != ESP_OK) {
        return false;
    }
    // Pressure in Pa -> barometric altitude in cm
    const float p_pa = static_cast<float>(read_be_i32(raw));
    if (p_pa <= 0.0f) {
        return false;
    }
    const float alt_m = 44330.0f * (1.0f - std::pow(p_pa / 101325.0f, 0.190294957f));
    *out_alt_cm = static_cast<int32_t>(std::llround(alt_m * 100.0f));
    return true;
}

bool ImuBaroI2cDriver::sample_into(v2v::VectorSample* sample) {
    if (!sample) {
        return false;
    }
    bool ok_imu = read_imu(&sample->accel_long_cms2, &sample->accel_z_cms2, &sample->yaw_rate_mrads);
    bool ok_baro = read_baro_alt_cm(&sample->baro_alt_cm);
    sample->baro_valid = ok_baro;
    return ok_imu;
}

} // namespace v2v_esp32
