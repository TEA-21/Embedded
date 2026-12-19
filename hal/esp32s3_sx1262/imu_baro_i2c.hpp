#pragma once

#include "driver/i2c_master.h"
#include "sal.hpp"

#include <cstdint>

namespace v2v_esp32 {

// Zero-alloc I2C IMU (accel/gyro) + Barometer driver.
class ImuBaroI2cDriver {
public:
    bool init(i2c_master_dev_handle_t imu_dev, i2c_master_dev_handle_t baro_dev);
    bool read_imu(int16_t* out_accel_long_cms2, int16_t* out_accel_z_cms2, int16_t* out_yaw_rate_mrads);
    bool read_baro_alt_cm(int32_t* out_alt_cm);
    bool sample_into(v2v::VectorSample* sample);

private:
    i2c_master_dev_handle_t imu_dev_ = nullptr;
    i2c_master_dev_handle_t baro_dev_ = nullptr;
};

} // namespace v2v_esp32
