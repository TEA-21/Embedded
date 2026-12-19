#pragma once

#include "sal.hpp"
#include "v2v_config.hpp"

#include <cstdint>

namespace v2v {

constexpr double kEarthRadiusM = 6371000.0;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

class LightweightEkf {
public:
    void reset();
    void step(const VectorSample& sample, const V2VConfig& cfg);
    const HostKinematicState& state() const { return state_; }

private:
    HostKinematicState state_{};
    bool initialized_ = false;
    bool heading_initialized_ = false;
    uint32_t last_step_ms_ = 0;
    uint32_t last_gnss_ms_ = 0;
    uint32_t last_baro_ms_ = 0;
    double cos_lat0_ = 1.0;

    float P_xy_[4][4]{};
    float P_z_[3][3]{};
    float baro_bias_m_ = 0.0f;
    float yaw_lpf_rads_ = 0.0f;

    void update_scalar_xy(int idx, float z, float r);
    void update_baro(float z_baro, float r);
    void update_gnss_alt(float z_gnss, float r);
};

} // namespace v2v
