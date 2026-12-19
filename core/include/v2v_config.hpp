#pragma once

#include <cstdint>

namespace v2v {

struct V2VConfig {
    uint8_t drone_3d_mode = 0;
    uint8_t length_dm = 45;
    uint8_t width_dm = 18;
    uint8_t enable_ttl_relay = 0;
    float ekf_q_pos = 0.05f;
    float ekf_q_vel = 0.50f;
    float ekf_r_gnss_scale = 1.0f;
    float ekf_r_vel_scale = 0.25f;
    float ekf_r_baro = 0.35f;
    float ekf_q_baro_bias = 0.002f;
    float alpha_gnss = 0.15f;
    float yaw_lpf_alpha = 0.25f;
    float omega_thresh_rads = 0.08f;
    float d_min_m = 40.0f;
    float t_horizon_s = 4.0f;
    float d_margin_m = 20.0f;
    float t_warn_s = 3.5f;
    float k_hdop = 1.5f;
    float r_buffer_m = 2.5f;
    float r_safe_z_m = 5.0f;
    float r_safe_scalar_m = 5.0f;
    float cbr_target = 0.25f;
    float cbr_throttle_thresh = 0.20f;
    float a_max_mps2 = 15.0f;
    float v_max_mps = 70.0f;
    float pos_tol_m = 6.0f;
    uint32_t n_active_power_thresh = 8;
};

} // namespace v2v
