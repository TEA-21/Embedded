#include "malloc_trap.hpp"
#include "sim_hal.hpp"
#include "v2v_engine.hpp"

#include <cstring>
#include <new>

#ifdef _WIN32
#ifdef V2V_BUILD_DLL
#define V2V_API __declspec(dllexport)
#else
#define V2V_API __declspec(dllimport)
#endif
#else
#define V2V_API __attribute__((visibility("default")))
#endif

extern "C" {

struct V2VSimConfig {
    uint8_t drone_3d_mode;
    uint8_t length_dm;
    uint8_t width_dm;
    uint8_t enable_ttl_relay;
    float ekf_q_pos;
    float ekf_q_vel;
    float ekf_r_gnss_scale;
    float ekf_r_vel_scale;
    float ekf_r_baro;
    float ekf_q_baro_bias;
    float alpha_gnss;
    float yaw_lpf_alpha;
    float omega_thresh_rads;
    float d_min_m;
    float t_horizon_s;
    float d_margin_m;
    float t_warn_s;
    float k_hdop;
    float r_buffer_m;
    float r_safe_z_m;
    float r_safe_scalar_m;
    float cbr_target;
    float cbr_throttle_thresh;
    float a_max_mps2;
    float v_max_mps;
    float pos_tol_m;
    uint32_t n_active_power_thresh;
};

struct V2VSimVectorInput {
    uint32_t timestamp_ms;
    int32_t lat_e7;
    int32_t lon_e7;
    int32_t alt_cm;
    int32_t baro_alt_cm;
    int16_t gnss_vx_cms;
    int16_t gnss_vy_cms;
    uint16_t hdop_cm;
    uint16_t vdop_cm;
    int16_t accel_long_cms2;
    int16_t accel_z_cms2;
    int16_t yaw_rate_mrads;
    uint8_t gnss_valid;
    uint8_t baro_valid;
    uint8_t status_flags;
    uint8_t reserved0[3];
};

struct V2VSimPacketBytes {
    uint8_t data[108];
};

struct V2VSimTxFrame {
    uint8_t data[108];
    int8_t tx_power_dbm;
    uint8_t is_relay;
    uint8_t reserved[2];
};

struct V2VSimAlert {
    uint8_t triggered;
    uint8_t level;
    uint16_t reserved0;
    uint32_t peer_id;
    float tcpa_s;
    float dcpa_m;
};

struct V2VSimStats {
    uint64_t last_steps1_7_ns;
    uint64_t max_steps1_7_ns;
    uint64_t last_total_rx_ns;
    uint64_t ecdsa_calls;
    uint64_t alerts_count;
    uint64_t heap_allocs;
    float cbr;
    uint32_t n_active;
};

static_assert(sizeof(V2VSimVectorInput) == 40, "V2VSimVectorInput must be 40 bytes");
static_assert(sizeof(V2VSimPacketBytes) == 108, "V2VSimPacketBytes must be 108 bytes");
static_assert(sizeof(V2VSimTxFrame) == 112, "V2VSimTxFrame must be 112 bytes");
static_assert(sizeof(V2VSimAlert) == 16, "V2VSimAlert must be 16 bytes");

struct V2VSimNode {
    v2v::V2VEngine engine;
    v2v_sim::SimHalState hal_state;
    v2v::V2VHalOps hal_ops;
    uint32_t last_now_ms;
    uint64_t heap_allocs;
};

namespace {

v2v::V2VConfig to_core_config(const V2VSimConfig* cfg) {
    v2v::V2VConfig out{};
    if (!cfg) {
        return out;
    }
    out.drone_3d_mode = cfg->drone_3d_mode;
    out.length_dm = cfg->length_dm;
    out.width_dm = cfg->width_dm;
    out.enable_ttl_relay = cfg->enable_ttl_relay;
    out.ekf_q_pos = cfg->ekf_q_pos;
    out.ekf_q_vel = cfg->ekf_q_vel;
    out.ekf_r_gnss_scale = cfg->ekf_r_gnss_scale;
    out.ekf_r_vel_scale = cfg->ekf_r_vel_scale;
    out.ekf_r_baro = cfg->ekf_r_baro;
    out.ekf_q_baro_bias = cfg->ekf_q_baro_bias;
    out.alpha_gnss = cfg->alpha_gnss;
    out.yaw_lpf_alpha = cfg->yaw_lpf_alpha;
    out.omega_thresh_rads = cfg->omega_thresh_rads;
    out.d_min_m = cfg->d_min_m;
    out.t_horizon_s = cfg->t_horizon_s;
    out.d_margin_m = cfg->d_margin_m;
    out.t_warn_s = cfg->t_warn_s;
    out.k_hdop = cfg->k_hdop;
    out.r_buffer_m = cfg->r_buffer_m;
    out.r_safe_z_m = cfg->r_safe_z_m;
    out.r_safe_scalar_m = cfg->r_safe_scalar_m;
    out.cbr_target = cfg->cbr_target;
    out.cbr_throttle_thresh = cfg->cbr_throttle_thresh;
    out.a_max_mps2 = cfg->a_max_mps2;
    out.v_max_mps = cfg->v_max_mps;
    out.pos_tol_m = cfg->pos_tol_m;
    out.n_active_power_thresh = cfg->n_active_power_thresh;
    return out;
}

} // namespace

V2V_API void v2v_default_config(V2VSimConfig* out_cfg) {
    if (!out_cfg) {
        return;
    }
    v2v::V2VConfig def{};
    out_cfg->drone_3d_mode = def.drone_3d_mode;
    out_cfg->length_dm = def.length_dm;
    out_cfg->width_dm = def.width_dm;
    out_cfg->enable_ttl_relay = def.enable_ttl_relay;
    out_cfg->ekf_q_pos = def.ekf_q_pos;
    out_cfg->ekf_q_vel = def.ekf_q_vel;
    out_cfg->ekf_r_gnss_scale = def.ekf_r_gnss_scale;
    out_cfg->ekf_r_vel_scale = def.ekf_r_vel_scale;
    out_cfg->ekf_r_baro = def.ekf_r_baro;
    out_cfg->ekf_q_baro_bias = def.ekf_q_baro_bias;
    out_cfg->alpha_gnss = def.alpha_gnss;
    out_cfg->yaw_lpf_alpha = def.yaw_lpf_alpha;
    out_cfg->omega_thresh_rads = def.omega_thresh_rads;
    out_cfg->d_min_m = def.d_min_m;
    out_cfg->t_horizon_s = def.t_horizon_s;
    out_cfg->d_margin_m = def.d_margin_m;
    out_cfg->t_warn_s = def.t_warn_s;
    out_cfg->k_hdop = def.k_hdop;
    out_cfg->r_buffer_m = def.r_buffer_m;
    out_cfg->r_safe_z_m = def.r_safe_z_m;
    out_cfg->r_safe_scalar_m = def.r_safe_scalar_m;
    out_cfg->cbr_target = def.cbr_target;
    out_cfg->cbr_throttle_thresh = def.cbr_throttle_thresh;
    out_cfg->a_max_mps2 = def.a_max_mps2;
    out_cfg->v_max_mps = def.v_max_mps;
    out_cfg->pos_tol_m = def.pos_tol_m;
    out_cfg->n_active_power_thresh = def.n_active_power_thresh;
}

V2V_API V2VSimNode* v2v_node_create(uint32_t pseudonym_id, const V2VSimConfig* cfg) {
    v2v_test::install_malloc_trap();
    auto* node = new (std::nothrow) V2VSimNode();
    if (!node) {
        return nullptr;
    }
    node->last_now_ms = 0;
    node->heap_allocs = 0;
    v2v_sim::sim_hal_init(&node->hal_state, &node->hal_ops);
    node->engine.init(pseudonym_id, to_core_config(cfg), node->hal_ops);
    return node;
}

V2V_API void v2v_node_destroy(V2VSimNode* node) {
    delete node;
}

V2V_API void v2v_node_set_config(V2VSimNode* node, const V2VSimConfig* cfg) {
    if (!node || !cfg) {
        return;
    }
    node->engine.set_config(to_core_config(cfg));
}

V2V_API void v2v_node_step_sensors(V2VSimNode* node, const V2VSimVectorInput* sample, uint64_t now_us) {
    if (!node || !sample) {
        return;
    }
    uint64_t before = v2v_test::hot_path_alloc_count();
    {
        v2v_test::HotPathAllocGuard guard;
        node->hal_state.sim_now_ms = sample->timestamp_ms;
        node->hal_state.sim_now_us = now_us;
        node->last_now_ms = sample->timestamp_ms;

        v2v::VectorSample s{};
        s.lat_e7 = sample->lat_e7;
        s.lon_e7 = sample->lon_e7;
        s.alt_cm = sample->alt_cm;
        s.baro_alt_cm = sample->baro_alt_cm;
        s.gnss_vx_cms = sample->gnss_vx_cms;
        s.gnss_vy_cms = sample->gnss_vy_cms;
        s.hdop_cm = sample->hdop_cm;
        s.vdop_cm = sample->vdop_cm;
        s.accel_long_cms2 = sample->accel_long_cms2;
        s.accel_z_cms2 = sample->accel_z_cms2;
        s.yaw_rate_mrads = sample->yaw_rate_mrads;
        s.gnss_valid = (sample->gnss_valid != 0);
        s.baro_valid = (sample->baro_valid != 0);
        s.status_flags = sample->status_flags;
        s.timestamp_ms = sample->timestamp_ms;
        node->engine.step_sensors(s);
    }
    node->heap_allocs += (v2v_test::hot_path_alloc_count() - before);
}

V2V_API int32_t v2v_node_poll_tx(V2VSimNode* node, uint32_t now_ms, uint64_t now_us,
                                 V2VSimTxFrame* out_frames, int32_t max_frames) {
    if (!node || !out_frames || max_frames <= 0) {
        return 0;
    }
    int32_t sent = 0;
    uint64_t before = v2v_test::hot_path_alloc_count();
    {
        v2v_test::HotPathAllocGuard guard;
        node->hal_state.sim_now_ms = now_ms;
        node->hal_state.sim_now_us = now_us;
        node->hal_state.tx_count = 0;
        node->last_now_ms = now_ms;

        bool is_relay[v2v_sim::SimHalState::kTxRingCap]{};
        int cap = max_frames < v2v_sim::SimHalState::kTxRingCap ? max_frames : v2v_sim::SimHalState::kTxRingCap;
        sent = node->engine.poll_tx(now_ms, is_relay, cap);
        int copy_n = sent < node->hal_state.tx_count ? sent : node->hal_state.tx_count;
        for (int i = 0; i < copy_n; ++i) {
            std::memcpy(out_frames[i].data, node->hal_state.tx_ring[i].data, 108);
            out_frames[i].tx_power_dbm = node->hal_state.tx_ring[i].tx_power_dbm;
            out_frames[i].is_relay = is_relay[i] ? 1 : 0;
            out_frames[i].reserved[0] = 0;
            out_frames[i].reserved[1] = 0;
        }
        sent = copy_n;
    }
    node->heap_allocs += (v2v_test::hot_path_alloc_count() - before);
    return sent;
}

V2V_API int32_t v2v_node_on_rx(V2VSimNode* node, uint32_t now_ms, uint64_t now_us,
                               const V2VSimPacketBytes* pkt, V2VSimAlert* out_alert) {
    if (!node || !pkt) {
        return 0;
    }
    int32_t triggered = 0;
    uint64_t before = v2v_test::hot_path_alloc_count();
    {
        v2v_test::HotPathAllocGuard guard;
        node->hal_state.sim_now_ms = now_ms;
        node->hal_state.sim_now_us = now_us;
        node->hal_state.alert_fired = false;
        node->last_now_ms = now_ms;

        v2v::V2VPacket core_pkt{};
        std::memcpy(&core_pkt, pkt->data, 108);
        v2v::RxAlertResult res = node->engine.on_rx(core_pkt, now_ms);
        triggered = res.triggered ? 1 : 0;
        if (out_alert) {
            out_alert->triggered = res.triggered ? 1 : 0;
            out_alert->level = static_cast<uint8_t>(res.level);
            out_alert->reserved0 = 0;
            out_alert->peer_id = res.peer_id;
            out_alert->tcpa_s = res.tcpa_s;
            out_alert->dcpa_m = res.dcpa_m;
        }
    }
    node->heap_allocs += (v2v_test::hot_path_alloc_count() - before);
    return triggered;
}

V2V_API void v2v_node_get_stats(const V2VSimNode* node, V2VSimStats* out_stats) {
    if (!node || !out_stats) {
        return;
    }
    v2v::EngineStats s = node->engine.stats(node->last_now_ms);
    out_stats->last_steps1_7_ns = s.last_steps1_7_ns;
    out_stats->max_steps1_7_ns = s.max_steps1_7_ns;
    out_stats->last_total_rx_ns = s.last_total_rx_ns;
    out_stats->ecdsa_calls = s.ecdsa_calls;
    out_stats->alerts_count = s.alerts_count;
    out_stats->heap_allocs = node->heap_allocs;
    out_stats->cbr = s.cbr;
    out_stats->n_active = s.n_active;
}

V2V_API uint8_t v2v_node_has_verified_peer(const V2VSimNode* node, uint32_t peer_id) {
    if (!node) {
        return 0;
    }
    // Cast away const to allow evict_expired inside has_verified_peer at last_now_ms
    auto* mut_node = const_cast<V2VSimNode*>(node);
    return mut_node->engine.has_verified_peer(peer_id, mut_node->last_now_ms) ? 1 : 0;
}

V2V_API void v2v_sign_packet_for_test(uint32_t pseudonym_id, V2VSimPacketBytes* pkt) {
    if (!pkt) {
        return;
    }
    v2v::V2VPacket core_pkt{};
    std::memcpy(&core_pkt, pkt->data, 108);
    v2v_sim::sim_hal_sign_packet(pseudonym_id, &core_pkt);
    std::memcpy(pkt->data, &core_pkt, 108);
}

} // extern "C"
