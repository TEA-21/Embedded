#include "ekf.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace v2v {

namespace {

constexpr float kPiF = 3.14159265358979323846f;

float wrap_pi(float a) {
    while (a > kPiF) {
        a -= 2.0f * kPiF;
    }
    while (a < -kPiF) {
        a += 2.0f * kPiF;
    }
    return a;
}

} // namespace

void LightweightEkf::reset() {
    std::memset(&state_, 0, sizeof(state_));
    state_.mode = SensorMode::Vector3D;
    initialized_ = false;
    heading_initialized_ = false;
    last_step_ms_ = 0;
    last_gnss_ms_ = 0;
    last_baro_ms_ = 0;
    cos_lat0_ = 1.0;
    std::memset(P_xy_, 0, sizeof(P_xy_));
    std::memset(P_z_, 0, sizeof(P_z_));
    baro_bias_m_ = 0.0f;
    yaw_lpf_rads_ = 0.0f;
}

void LightweightEkf::update_scalar_xy(int idx, float z, float r) {
    float x[4] = {state_.px_m, state_.py_m, state_.vx_mps, state_.vy_mps};
    float y = z - x[idx];
    float s = P_xy_[idx][idx] + std::max(0.01f, r);
    float inv_s = 1.0f / s;
    float k[4];
    for (int i = 0; i < 4; ++i) {
        k[i] = P_xy_[i][idx] * inv_s;
        x[i] += k[i] * y;
    }
    float p_row[4];
    for (int j = 0; j < 4; ++j) {
        p_row[j] = P_xy_[idx][j];
    }
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            P_xy_[i][j] -= k[i] * p_row[j];
        }
    }
    state_.px_m = x[0];
    state_.py_m = x[1];
    state_.vx_mps = x[2];
    state_.vy_mps = x[3];
}

void LightweightEkf::update_baro(float z_baro, float r) {
    float x[3] = {state_.pz_m, state_.vz_mps, baro_bias_m_};
    float y = z_baro - (x[0] + x[2]);
    float s = P_z_[0][0] + 2.0f * P_z_[0][2] + P_z_[2][2] + std::max(0.05f, r);
    float inv_s = 1.0f / s;
    float ph[3] = {
        P_z_[0][0] + P_z_[0][2],
        P_z_[1][0] + P_z_[1][2],
        P_z_[2][0] + P_z_[2][2],
    };
    float k[3] = {ph[0] * inv_s, ph[1] * inv_s, ph[2] * inv_s};
    for (int i = 0; i < 3; ++i) {
        x[i] += k[i] * y;
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            P_z_[i][j] -= k[i] * ph[j];
        }
    }
    state_.pz_m = x[0];
    state_.vz_mps = x[1];
    baro_bias_m_ = x[2];
}

void LightweightEkf::update_gnss_alt(float z_gnss, float r) {
    float x[3] = {state_.pz_m, state_.vz_mps, baro_bias_m_};
    float y = z_gnss - x[0];
    float s = P_z_[0][0] + std::max(0.05f, r);
    float inv_s = 1.0f / s;
    float k[3];
    for (int i = 0; i < 3; ++i) {
        k[i] = P_z_[i][0] * inv_s;
        x[i] += k[i] * y;
    }
    float p_row[3] = {P_z_[0][0], P_z_[0][1], P_z_[0][2]};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            P_z_[i][j] -= k[i] * p_row[j];
        }
    }
    state_.pz_m = x[0];
    state_.vz_mps = x[1];
    baro_bias_m_ = x[2];
}

void LightweightEkf::step(const VectorSample& sample, const V2VConfig& cfg) {
    state_.status_flags = sample.status_flags;
    state_.timestamp_ms = sample.timestamp_ms;

    float yaw_raw = static_cast<float>(sample.yaw_rate_mrads) * 0.001f;
    yaw_lpf_rads_ = yaw_lpf_rads_ + cfg.yaw_lpf_alpha * (yaw_raw - yaw_lpf_rads_);
    state_.yaw_rate_rads = yaw_lpf_rads_;
    state_.accel_long_mps2 = static_cast<float>(sample.accel_long_cms2) * 0.01f;

    if (!initialized_) {
        if (!sample.gnss_valid) {
            return;
        }
        initialized_ = true;
        state_.valid = true;
        state_.mode = SensorMode::Vector3D;
        state_.lat0_e7 = sample.lat_e7;
        state_.lon0_e7 = sample.lon_e7;
        state_.alt0_cm = sample.alt_cm;
        cos_lat0_ = std::cos(static_cast<double>(sample.lat_e7) * 1e-7 * kDegToRad);
        state_.px_m = 0.0f;
        state_.py_m = 0.0f;
        state_.pz_m = 0.0f;
        state_.vx_mps = static_cast<float>(sample.gnss_vx_cms) * 0.01f;
        state_.vy_mps = static_cast<float>(sample.gnss_vy_cms) * 0.01f;
        state_.vz_mps = 0.0f;

        float hdop_m = std::max(0.5f, static_cast<float>(sample.hdop_cm) * 0.01f);
        P_xy_[0][0] = hdop_m * hdop_m;
        P_xy_[1][1] = hdop_m * hdop_m;
        P_xy_[2][2] = 1.0f;
        P_xy_[3][3] = 1.0f;

        P_z_[0][0] = hdop_m * hdop_m;
        P_z_[1][1] = 1.0f;
        P_z_[2][2] = 1.0f;

        float spd = std::hypot(state_.vx_mps, state_.vy_mps);
        if (spd > 1.5f) {
            state_.theta_enu_rad = std::atan2(state_.vy_mps, state_.vx_mps);
            heading_initialized_ = true;
        } else {
            state_.theta_enu_rad = 0.0f;
            heading_initialized_ = false;
        }
        state_.fused_hdop_cm = static_cast<uint16_t>(
            std::min(65535.0f, std::sqrt(P_xy_[0][0] + P_xy_[1][1]) * 100.0f));
        last_step_ms_ = sample.timestamp_ms;
        last_gnss_ms_ = sample.timestamp_ms;
        return;
    }

    int32_t dt_ms = static_cast<int32_t>(sample.timestamp_ms - last_step_ms_);
    if (dt_ms <= 0) {
        dt_ms = 10;
    }
    float dt = std::min(0.25f, static_cast<float>(dt_ms) * 0.001f);
    last_step_ms_ = sample.timestamp_ms;

    // Predict heading + XY
    float ax = 0.0f;
    float ay = 0.0f;
    if (heading_initialized_) {
        float dtheta = yaw_raw * dt;
        state_.theta_enu_rad = wrap_pi(state_.theta_enu_rad + dtheta);
        float c = std::cos(dtheta);
        float s = std::sin(dtheta);
        float vx_rot = state_.vx_mps * c - state_.vy_mps * s;
        float vy_rot = state_.vx_mps * s + state_.vy_mps * c;
        state_.vx_mps = vx_rot;
        state_.vy_mps = vy_rot;
        ax = state_.accel_long_mps2 * std::cos(state_.theta_enu_rad);
        ay = state_.accel_long_mps2 * std::sin(state_.theta_enu_rad);
    }

    state_.px_m += state_.vx_mps * dt + 0.5f * ax * dt * dt;
    state_.py_m += state_.vy_mps * dt + 0.5f * ay * dt * dt;
    state_.vx_mps += ax * dt;
    state_.vy_mps += ay * dt;

    // P_xy = F * P_xy * F^T + Q
    float p00 = P_xy_[0][0], p01 = P_xy_[0][1], p02 = P_xy_[0][2], p03 = P_xy_[0][3];
    float p10 = P_xy_[1][0], p11 = P_xy_[1][1], p12 = P_xy_[1][2], p13 = P_xy_[1][3];
    float p20 = P_xy_[2][0], p21 = P_xy_[2][1], p22 = P_xy_[2][2], p23 = P_xy_[2][3];
    float p30 = P_xy_[3][0], p31 = P_xy_[3][1], p32 = P_xy_[3][2], p33 = P_xy_[3][3];

    P_xy_[0][0] = p00 + dt * (p20 + p02) + dt * dt * p22 + cfg.ekf_q_pos * dt;
    P_xy_[0][1] = p01 + dt * (p21 + p03) + dt * dt * p23;
    P_xy_[0][2] = p02 + dt * p22;
    P_xy_[0][3] = p03 + dt * p23;

    P_xy_[1][0] = p10 + dt * (p30 + p12) + dt * dt * p32;
    P_xy_[1][1] = p11 + dt * (p31 + p13) + dt * dt * p33 + cfg.ekf_q_pos * dt;
    P_xy_[1][2] = p12 + dt * p32;
    P_xy_[1][3] = p13 + dt * p33;

    P_xy_[2][0] = p20 + dt * p22;
    P_xy_[2][1] = p21 + dt * p23;
    P_xy_[2][2] = p22 + cfg.ekf_q_vel * dt;
    P_xy_[2][3] = p23;

    P_xy_[3][0] = p30 + dt * p32;
    P_xy_[3][1] = p31 + dt * p33;
    P_xy_[3][2] = p32;
    P_xy_[3][3] = p33 + cfg.ekf_q_vel * dt;

    // Predict Z
    float az = static_cast<float>(sample.accel_z_cms2) * 0.01f;
    state_.pz_m += state_.vz_mps * dt + 0.5f * az * dt * dt;
    state_.vz_mps += az * dt;

    float pz00 = P_z_[0][0], pz01 = P_z_[0][1], pz02 = P_z_[0][2];
    float pz10 = P_z_[1][0], pz11 = P_z_[1][1], pz12 = P_z_[1][2];
    float pz20 = P_z_[2][0], pz21 = P_z_[2][1], pz22 = P_z_[2][2];

    P_z_[0][0] = pz00 + dt * (pz10 + pz01) + dt * dt * pz11 + cfg.ekf_q_pos * dt;
    P_z_[0][1] = pz01 + dt * pz11;
    P_z_[0][2] = pz02 + dt * pz12;
    P_z_[1][0] = pz10 + dt * pz11;
    P_z_[1][1] = pz11 + cfg.ekf_q_vel * dt;
    P_z_[1][2] = pz12;
    P_z_[2][0] = pz20 + dt * pz21;
    P_z_[2][1] = pz21;
    P_z_[2][2] = pz22 + cfg.ekf_q_baro_bias * dt;

    if (sample.gnss_valid) {
        float gx = static_cast<float>(
            (static_cast<double>(sample.lon_e7 - state_.lon0_e7) * 1e-7 * kDegToRad) * cos_lat0_ * kEarthRadiusM);
        float gy = static_cast<float>(
            (static_cast<double>(sample.lat_e7 - state_.lat0_e7) * 1e-7 * kDegToRad) * kEarthRadiusM);
        float hdop_m = std::max(0.5f, static_cast<float>(sample.hdop_cm) * 0.01f);
        float r_pos = std::max(0.25f, hdop_m * hdop_m * cfg.ekf_r_gnss_scale);
        float r_vel = std::max(0.05f, cfg.ekf_r_vel_scale);

        update_scalar_xy(0, gx, r_pos);
        update_scalar_xy(1, gy, r_pos);
        float gvx = static_cast<float>(sample.gnss_vx_cms) * 0.01f;
        float gvy = static_cast<float>(sample.gnss_vy_cms) * 0.01f;
        update_scalar_xy(2, gvx, r_vel);
        update_scalar_xy(3, gvy, r_vel);

        float spd = std::hypot(gvx, gvy);
        if (spd > 1.5f) {
            float theta_gnss = std::atan2(gvy, gvx);
            if (!heading_initialized_) {
                state_.theta_enu_rad = theta_gnss;
                heading_initialized_ = true;
            } else {
                state_.theta_enu_rad = wrap_pi(
                    state_.theta_enu_rad + cfg.alpha_gnss * wrap_pi(theta_gnss - state_.theta_enu_rad));
            }
        }

        float vdop_m = (sample.vdop_cm > 0) ? (static_cast<float>(sample.vdop_cm) * 0.01f) : (1.5f * hdop_m);
        float r_alt = std::max(0.25f, vdop_m * vdop_m * cfg.ekf_r_gnss_scale);
        float gz = static_cast<float>(sample.alt_cm - state_.alt0_cm) * 0.01f;
        update_gnss_alt(gz, r_alt);
        last_gnss_ms_ = sample.timestamp_ms;
    }

    if (sample.baro_valid) {
        float bz = static_cast<float>(sample.baro_alt_cm - state_.alt0_cm) * 0.01f;
        update_baro(bz, cfg.ekf_r_baro);
        last_baro_ms_ = sample.timestamp_ms;
    }

    state_.fused_hdop_cm = static_cast<uint16_t>(
        std::min(65535.0f, std::sqrt(std::max(0.0f, P_xy_[0][0] + P_xy_[1][1])) * 100.0f));
}

} // namespace v2v
