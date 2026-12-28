#include "collision.hpp"
#include "ekf.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace v2v {

void RelayQueue::reset() {
    std::memset(frames, 0, sizeof(frames));
    head = 0;
    tail = 0;
    count = 0;
    last_relay_ms = 0;
}

bool RelayQueue::push(const V2VPacket& pkt) {
    if (count >= kCapacity) {
        return false;
    }
    frames[tail] = pkt;
    tail = (tail + 1) % kCapacity;
    ++count;
    return true;
}

bool RelayQueue::peek(V2VPacket* out) const {
    if (count <= 0) {
        return false;
    }
    if (out) {
        *out = frames[head];
    }
    return true;
}

bool RelayQueue::pop(V2VPacket* out) {
    if (count <= 0) {
        return false;
    }
    if (out) {
        *out = frames[head];
    }
    head = (head + 1) % kCapacity;
    --count;
    return true;
}

namespace {

inline uint64_t read_ns(const V2VHalOps& hal) {
    return hal.now_us ? (hal.now_us(hal.user_ctx) * 1000ULL) : 0ULL;
}

AlertLevel level_from_tcpa(float tcpa_s) {
    if (tcpa_s <= 1.2f) {
        return AlertLevel::Critical;
    }
    if (tcpa_s <= 2.5f) {
        return AlertLevel::Warning;
    }
    return AlertLevel::Advisory;
}

void enqueue_verified_relay(const V2VPacket& pkt, const V2VConfig& cfg,
                            TtlRelayRing& relay_ring, RelayQueue& relay_queue) {
    if (!cfg.enable_ttl_relay || pkt_is_scalar(pkt.version_flags) || !pkt_has_ttl(pkt.version_flags)) {
        return;
    }
    if (relay_ring.seen(pkt.pseudonym_id, pkt.seq_num)) {
        return;
    }
    V2VPacket relayed = pkt;
    relayed.version_flags = static_cast<uint8_t>(relayed.version_flags & ~kFlagTtlRelay);
    if (relay_queue.push(relayed)) {
        relay_ring.record(pkt.pseudonym_id, pkt.seq_num);
    }
}

void step_ctrv_point(float& x, float& y, float& theta, float v, float omega, float dt) {
    if (std::fabs(omega) > 1e-4f) {
        float new_theta = theta + omega * dt;
        float r = v / omega;
        x += r * (std::sin(new_theta) - std::sin(theta));
        y += r * (std::cos(theta) - std::cos(new_theta));
        theta = new_theta;
    } else {
        x += v * std::cos(theta) * dt;
        y += v * std::sin(theta) * dt;
    }
}

bool solve_cv_3d_cylinder(float rx, float ry, float rz, float rvx, float rvy, float rvz,
                          float r_safe_xy, float r_safe_z, float t_warn,
                          float* out_tcpa, float* out_dcpa) {
    float tz0 = 0.0f;
    float tz1 = t_warn;
    if (std::fabs(rvz) < 1e-5f) {
        if (std::fabs(rz) >= r_safe_z) {
            return false;
        }
    } else {
        float t1 = (-r_safe_z - rz) / rvz;
        float t2 = (r_safe_z - rz) / rvz;
        tz0 = std::max(0.0f, std::min(t1, t2));
        tz1 = std::min(t_warn, std::max(t1, t2));
        if (tz0 >= tz1) {
            return false;
        }
    }

    float a = rvx * rvx + rvy * rvy;
    float b = 2.0f * (rx * rvx + ry * rvy);
    float c = rx * rx + ry * ry - r_safe_xy * r_safe_xy;

    float txy0 = 0.0f;
    float txy1 = t_warn;
    if (a < 1e-6f) {
        if (c >= 0.0f) {
            return false;
        }
    } else {
        float disc = b * b - 4.0f * a * c;
        if (disc <= 0.0f) {
            return false;
        }
        float sq = std::sqrt(disc);
        txy0 = std::max(0.0f, (-b - sq) / (2.0f * a));
        txy1 = std::min(t_warn, (-b + sq) / (2.0f * a));
        if (txy0 >= txy1) {
            return false;
        }
    }

    float t_start = std::max(tz0, txy0);
    float t_end = std::min(tz1, txy1);
    if (t_start >= t_end || t_start >= t_warn) {
        return false;
    }

    float rdotv = rx * rvx + ry * rvy + rz * rvz;
    if (t_start <= 1e-4f && rdotv >= 0.0f) {
        return false;
    }

    float t_eval = std::max(0.001f, t_start);
    float cx = rx + rvx * t_eval;
    float cy = ry + rvy * t_eval;
    *out_tcpa = t_eval;
    *out_dcpa = std::hypot(cx, cy);
    return true;
}

void commit_verified_entry(NeighborEntry* e, const V2VPacket& pkt, uint32_t now_ms,
                           float dist_m, float d_thresh_m) {
    bool was_verified = e->verified_valid;
    e->last_seen_ms = now_ms;
    e->distance_m = dist_m;
    e->d_thresh_m = d_thresh_m;
    e->verified_valid = true;
    e->verified_seen_ms = now_ms;

    if (!was_verified) {
        e->verified_seq_num = pkt.seq_num;
        e->verified_replay_mask_64 = 1ULL;
        e->verified_pkt_ts_ms = pkt.timestamp_ms;
        e->verified_lat_e7 = pkt.lat_e7;
        e->verified_lon_e7 = pkt.lon_e7;
        e->verified_alt_cm = pkt.alt_cm;
        e->verified_vx_mps = static_cast<float>(pkt.vx_cms) * 0.01f;
        e->verified_vy_mps = static_cast<float>(pkt.vy_cms) * 0.01f;
        e->verified_vz_mps = static_cast<float>(pkt.vz_cms) * 0.01f;
    } else {
        int16_t seq_delta = static_cast<int16_t>(pkt.seq_num - e->verified_seq_num);
        update_verified_replay(*e, pkt.seq_num);
        if (seq_delta > 0) {
            e->verified_pkt_ts_ms = pkt.timestamp_ms;
            e->verified_lat_e7 = pkt.lat_e7;
            e->verified_lon_e7 = pkt.lon_e7;
            e->verified_alt_cm = pkt.alt_cm;
            e->verified_vx_mps = static_cast<float>(pkt.vx_cms) * 0.01f;
            e->verified_vy_mps = static_cast<float>(pkt.vy_cms) * 0.01f;
            e->verified_vz_mps = static_cast<float>(pkt.vz_cms) * 0.01f;
        }
    }
}

} // namespace

RxHotpathCandidate evaluate_rx_hotpath(
    const V2VPacket& pkt,
    uint32_t now_ms,
    uint32_t self_id,
    const HostKinematicState& host,
    const ScalarUwbCache& uwb_cache,
    const V2VConfig& cfg,
    const V2VHalOps& hal,
    NeighborTable& neighbors,
    ExactFrameRing& exact_ring,
    const TtlRelayRing& relay_ring,
    const NegativeCryptoCache& neg_cache,
    CongestionController& congestion) {

    RxHotpathCandidate cand{};
    cand.pkt = pkt;
    cand.rx_now_ms = now_ms;
    cand.t0_ns = read_ns(hal);
    RxAlertResult& res = cand.immediate_result;

    congestion.record_airtime(now_ms);
    congestion.record_sender(pkt.pseudonym_id, now_ms);

    if (pkt_version(pkt.version_flags) != kProtocolVersion || pkt.pseudonym_id == self_id) {
        res.steps1_7_ns = read_ns(hal) - cand.t0_ns;
        res.total_rx_ns = res.steps1_7_ns;
        return cand;
    }

    NeighborEntry* existing = neighbors.find(pkt.pseudonym_id, now_ms);

    // Step 1: Freshness & Replay Gate
    if (!check_freshness(now_ms, pkt.timestamp_ms)) {
        res.steps1_7_ns = read_ns(hal) - cand.t0_ns;
        res.total_rx_ns = res.steps1_7_ns;
        return cand;
    }
    if (existing != nullptr && existing->verified_valid && !check_verified_replay(*existing, pkt.seq_num)) {
        res.steps1_7_ns = read_ns(hal) - cand.t0_ns;
        res.total_rx_ns = res.steps1_7_ns;
        return cand;
    }

    uint32_t frame_hash = fnv1a_32(reinterpret_cast<const uint8_t*>(&pkt), 38);
    if (exact_ring.is_duplicate(pkt.pseudonym_id, pkt.seq_num, frame_hash, now_ms)) {
        res.steps1_7_ns = read_ns(hal) - cand.t0_ns;
        res.total_rx_ns = res.steps1_7_ns;
        return cand;
    }
    cand.frame_hash = frame_hash;

    // Scalar UWB mode (mode == 1)
    if (pkt_is_scalar(pkt.version_flags)) {
        cand.is_scalar = true;
        float host_alt_m = host.valid ? (static_cast<float>(host.alt0_cm) * 0.01f + host.pz_m) : 0.0f;
        float peer_alt_m = static_cast<float>(pkt.alt_cm) * 0.01f;
        if (!cfg.drone_3d_mode && host.valid && std::fabs(peer_alt_m - host_alt_m) > 7.0f) {
            neighbors.evict_if_unverified(pkt.pseudonym_id);
            res.steps1_7_ns = read_ns(hal) - cand.t0_ns;
            res.total_rx_ns = res.steps1_7_ns;
            return cand;
        }

        ScalarUwbSample uwb{};
        if (!uwb_cache.find_fresh(pkt.pseudonym_id, now_ms, &uwb)) {
            NeighborEntry* e = neighbors.upsert_or_alloc(pkt.pseudonym_id, now_ms);
            e->last_seen_ms = now_ms;
            e->distance_m = 0.0f;
            e->d_thresh_m = cfg.d_min_m;
            e->soft_valid = true;
            e->soft_seen_ms = now_ms;
            exact_ring.record(pkt.pseudonym_id, pkt.seq_num, frame_hash, now_ms);
            res.steps1_7_ns = read_ns(hal) - cand.t0_ns;
            res.total_rx_ns = res.steps1_7_ns;
            return cand;
        }

        bool threat = false;
        float tcpa = 0.0f;
        float dcpa = uwb.range_m;
        if (uwb.range_rate_mps < -0.1f) {
            tcpa = -uwb.range_m / uwb.range_rate_mps;
            dcpa = std::max(0.0f, uwb.range_m + uwb.range_rate_mps * tcpa);
            threat = (tcpa > 0.0f && tcpa < cfg.t_warn_s && dcpa < cfg.r_safe_scalar_m);
        } else if (uwb.range_m < cfg.r_safe_scalar_m && uwb.range_rate_mps < 0.0f) {
            tcpa = 0.001f;
            dcpa = uwb.range_m;
            threat = true;
        }

        res.steps1_7_ns = read_ns(hal) - cand.t0_ns;

        if (!threat) {
            NeighborEntry* e = neighbors.upsert_or_alloc(pkt.pseudonym_id, now_ms);
            e->last_seen_ms = now_ms;
            e->distance_m = uwb.range_m;
            e->d_thresh_m = cfg.d_min_m;
            e->soft_valid = true;
            e->soft_seen_ms = now_ms;
            exact_ring.record(pkt.pseudonym_id, pkt.seq_num, frame_hash, now_ms);
            res.total_rx_ns = read_ns(hal) - cand.t0_ns;
            return cand;
        }

        if (neg_cache.contains(pkt, now_ms)) {
            res.total_rx_ns = read_ns(hal) - cand.t0_ns;
            return cand;
        }
        cand.needs_verify = true;
        cand.is_relay_only = false;
        cand.dist_m = uwb.range_m;
        cand.d_thresh_m = cfg.d_min_m;
        cand.tcpa_s = tcpa;
        cand.dcpa_m = dcpa;
        return cand;
    }

    if (!host.valid) {
        res.steps1_7_ns = read_ns(hal) - cand.t0_ns;
        res.total_rx_ns = res.steps1_7_ns;
        return cand;
    }

    // Step 2: Local ENU Projection
    double cos_lat0 = std::cos(static_cast<double>(host.lat0_e7) * 1e-7 * kDegToRad);
    float jx = static_cast<float>(
        (static_cast<double>(pkt.lon_e7 - host.lon0_e7) * 1e-7 * kDegToRad) * cos_lat0 * kEarthRadiusM);
    float jy = static_cast<float>(
        (static_cast<double>(pkt.lat_e7 - host.lat0_e7) * 1e-7 * kDegToRad) * kEarthRadiusM);
    float jz = static_cast<float>(pkt.alt_cm - host.alt0_cm) * 0.01f;

    float rx = jx - host.px_m;
    float ry = jy - host.py_m;
    float rz = jz - host.pz_m;

    // Step 3: Vertical Switchback Gate (Ground Mode only)
    if (!cfg.drone_3d_mode && std::fabs(rz) > 7.0f) {
        neighbors.evict_if_unverified(pkt.pseudonym_id);
        res.steps1_7_ns = read_ns(hal) - cand.t0_ns;
        res.total_rx_ns = res.steps1_7_ns;
        return cand;
    }

    // Step 4: Speed-Adaptive Distance Gate
    float jvx = static_cast<float>(pkt.vx_cms) * 0.01f;
    float jvy = static_cast<float>(pkt.vy_cms) * 0.01f;
    float jvz = static_cast<float>(pkt.vz_cms) * 0.01f;

    float rvx = jvx - host.vx_mps;
    float rvy = jvy - host.vy_mps;
    float rvz = jvz - host.vz_mps;

    float d_xy = std::hypot(rx, ry);
    float d = cfg.drone_3d_mode ? std::sqrt(rx * rx + ry * ry + rz * rz) : d_xy;
    float v_rel = 0.0f;
    if (d > 1e-3f) {
        float rdotv = cfg.drone_3d_mode ? (rx * rvx + ry * rvy + rz * rvz) : (rx * rvx + ry * rvy);
        v_rel = std::max(0.0f, -rdotv / d);
    } else {
        v_rel = cfg.drone_3d_mode ? std::sqrt(rvx * rvx + rvy * rvy + rvz * rvz) : std::hypot(rvx, rvy);
    }
    float d_thresh = std::max(cfg.d_min_m, v_rel * cfg.t_horizon_s + cfg.d_margin_m);
    if (d > d_thresh) {
        neighbors.evict_if_unverified(pkt.pseudonym_id);
        res.steps1_7_ns = read_ns(hal) - cand.t0_ns;
        res.total_rx_ns = res.steps1_7_ns;
        return cand;
    }

    // Step 5 & Step 6: Trajectory Prediction + Dynamic Safety Radius
    float width_i = static_cast<float>(cfg.width_dm) * 0.1f;
    float width_j = static_cast<float>(unpack_width_dm(pkt.dim_dm)) * 0.1f;
    float hdop_i = static_cast<float>(host.fused_hdop_cm) * 0.01f;
    float hdop_j = static_cast<float>(pkt.hdop_cm) * 0.01f;
    float r_safe_xy = 0.5f * (width_i + width_j) +
                      cfg.k_hdop * std::sqrt(hdop_i * hdop_i + hdop_j * hdop_j) +
                      cfg.r_buffer_m;

    float omega_i = host.yaw_rate_rads;
    float omega_j = static_cast<float>(pkt.yaw_rate_mrads) * 0.001f;
    bool use_ctrv = (std::fabs(omega_i) > cfg.omega_thresh_rads) || (std::fabs(omega_j) > cfg.omega_thresh_rads);

    bool threat = false;
    float tcpa = 0.0f;
    float dcpa = d_xy;

    if (!cfg.drone_3d_mode) {
        float rdotv = rx * rvx + ry * rvy;
        float vi = std::hypot(host.vx_mps, host.vy_mps);
        float vj = std::hypot(jvx, jvy);
        bool parallel_overtake = (!use_ctrv) && (vi > 3.0f) && (vj > 3.0f) &&
                                 ((host.vx_mps * jvx + host.vy_mps * jvy) > 0.90f * vi * vj) &&
                                 (v_rel < 8.5f);
        if (!use_ctrv && !parallel_overtake) {
            float v2 = rvx * rvx + rvy * rvy;
            if (rdotv < 0.0f && v2 > 1e-4f) {
                if (d_xy < r_safe_xy) {
                    tcpa = 0.001f;
                    dcpa = d_xy;
                    threat = true;
                } else {
                    tcpa = -rdotv / v2;
                    float cx = rx + rvx * tcpa;
                    float cy = ry + rvy * tcpa;
                    dcpa = std::hypot(cx, cy);
                    threat = (tcpa > 0.0f && tcpa < cfg.t_warn_s && dcpa < r_safe_xy);
                }
            }
        } else if (use_ctrv) {
            float xi = 0.0f, yi = 0.0f;
            float vi = std::hypot(host.vx_mps, host.vy_mps);
            float thi = (vi > 0.2f) ? std::atan2(host.vy_mps, host.vx_mps) : host.theta_enu_rad;

            float xj = rx, yj = ry;
            float vj = std::hypot(jvx, jvy);
            float thj = (vj > 0.2f) ? std::atan2(jvy, jvx) : 0.0f;

            constexpr float kDt = 0.2f;
            float min_d = d_xy;
            float best_t = 0.0f;
            int steps = static_cast<int>(std::ceil(cfg.t_warn_s / kDt));
            for (int s = 1; s <= steps; ++s) {
                float t = static_cast<float>(s) * kDt;
                if (t > cfg.t_warn_s) {
                    break;
                }
                step_ctrv_point(xi, yi, thi, vi, omega_i, kDt);
                step_ctrv_point(xj, yj, thj, vj, omega_j, kDt);
                float sep = std::hypot(xj - xi, yj - yi);
                if (sep < min_d) {
                    min_d = sep;
                    best_t = t;
                }
            }
            if (d_xy < r_safe_xy && rdotv < 0.0f) {
                tcpa = 0.001f;
                dcpa = d_xy;
                threat = true;
            } else if (best_t > 0.0f && (min_d < d_xy || rdotv < 0.0f)) {
                tcpa = best_t;
                dcpa = min_d;
                threat = (tcpa > 0.0f && tcpa < cfg.t_warn_s && dcpa < r_safe_xy);
            }
        }
    } else {
        // Drone 3D Cylindrical Mode
        if (!use_ctrv) {
            threat = solve_cv_3d_cylinder(rx, ry, rz, rvx, rvy, rvz, r_safe_xy, cfg.r_safe_z_m,
                                          cfg.t_warn_s, &tcpa, &dcpa);
        } else {
            float xi = 0.0f, yi = 0.0f, zi = 0.0f;
            float vi = std::hypot(host.vx_mps, host.vy_mps);
            float thi = (vi > 0.2f) ? std::atan2(host.vy_mps, host.vx_mps) : host.theta_enu_rad;

            float xj = rx, yj = ry, zj = rz;
            float vj = std::hypot(jvx, jvy);
            float thj = (vj > 0.2f) ? std::atan2(jvy, jvx) : 0.0f;

            constexpr float kDt = 0.1f;
            int steps = static_cast<int>(std::ceil(cfg.t_warn_s / kDt));
            float min_d_in_cyl = 1e9f;
            float best_t = 0.0f;
            float rdotv3 = rx * rvx + ry * rvy + rz * rvz;
            for (int s = 1; s <= steps; ++s) {
                float t = static_cast<float>(s) * kDt;
                if (t > cfg.t_warn_s) {
                    break;
                }
                step_ctrv_point(xi, yi, thi, vi, omega_i, kDt);
                step_ctrv_point(xj, yj, thj, vj, omega_j, kDt);
                zi += host.vz_mps * kDt;
                zj += jvz * kDt;
                float sep_xy = std::hypot(xj - xi, yj - yi);
                float sep_z = std::fabs(zj - zi);
                if (sep_xy < r_safe_xy && sep_z < cfg.r_safe_z_m && sep_xy < min_d_in_cyl) {
                    min_d_in_cyl = sep_xy;
                    best_t = t;
                }
            }
            if (best_t > 0.0f && (min_d_in_cyl < d_xy || rdotv3 < 0.0f)) {
                tcpa = best_t;
                dcpa = min_d_in_cyl;
                threat = true;
            }
        }
    }

    // Step 7: Measure hot-path latency
    res.steps1_7_ns = read_ns(hal) - cand.t0_ns;

    if (!threat) {
        NeighborEntry* e = neighbors.upsert_or_alloc(pkt.pseudonym_id, now_ms);
        e->last_seen_ms = now_ms;
        e->distance_m = d;
        e->d_thresh_m = d_thresh;
        e->soft_valid = true;
        e->soft_seen_ms = now_ms;
        exact_ring.record(pkt.pseudonym_id, pkt.seq_num, frame_hash, now_ms);
        if (cfg.enable_ttl_relay && !pkt_is_scalar(pkt.version_flags) && pkt_has_ttl(pkt.version_flags) &&
            !relay_ring.seen(pkt.pseudonym_id, pkt.seq_num) && !neg_cache.contains(pkt, now_ms)) {
            cand.needs_verify = true;
            cand.is_relay_only = true;
            cand.is_scalar = false;
            cand.dist_m = d;
            cand.d_thresh_m = d_thresh;
            return cand;
        }
        res.total_rx_ns = read_ns(hal) - cand.t0_ns;
        return cand;
    }

    // Step 8 gate: negative cache check before requesting async ECDSA
    if (neg_cache.contains(pkt, now_ms)) {
        res.total_rx_ns = read_ns(hal) - cand.t0_ns;
        return cand;
    }
    cand.needs_verify = true;
    cand.is_relay_only = false;
    cand.is_scalar = false;
    cand.dist_m = d;
    cand.d_thresh_m = d_thresh;
    cand.tcpa_s = tcpa;
    cand.dcpa_m = dcpa;
    return cand;
}

RxAlertResult finalize_rx_verified(
    const RxHotpathCandidate& cand,
    bool sig_ok,
    uint32_t now_ms,
    const V2VConfig& cfg,
    const V2VHalOps& hal,
    NeighborTable& neighbors,
    ExactFrameRing& exact_ring,
    TtlRelayRing& relay_ring,
    NegativeCryptoCache& neg_cache,
    RelayQueue& relay_queue) {

    RxAlertResult res{};
    res.steps1_7_ns = cand.immediate_result.steps1_7_ns;
    res.ecdsa_called = true;

    if (!sig_ok) {
        neg_cache.insert(cand.pkt, now_ms);
        res.total_rx_ns = read_ns(hal) - cand.t0_ns;
        return res;
    }

    // Async duplicate-window guard for relay-only candidates
    if (cand.is_relay_only) {
        if (relay_ring.seen(cand.pkt.pseudonym_id, cand.pkt.seq_num)) {
            res.total_rx_ns = read_ns(hal) - cand.t0_ns;
            return res;
        }
        const NeighborEntry* prior = neighbors.find_const(cand.pkt.pseudonym_id);
        if (!check_physics_plausibility(cand.pkt, prior, cfg)) {
            res.total_rx_ns = read_ns(hal) - cand.t0_ns;
            return res;
        }
        enqueue_verified_relay(cand.pkt, cfg, relay_ring, relay_queue);
        res.total_rx_ns = read_ns(hal) - cand.t0_ns;
        return res;
    }

    // Async duplicate-window guard for threat candidates
    NeighborEntry* existing = neighbors.find(cand.pkt.pseudonym_id, now_ms);
    if ((existing != nullptr && existing->verified_valid && !check_verified_replay(*existing, cand.pkt.seq_num)) ||
        exact_ring.is_duplicate(cand.pkt.pseudonym_id, cand.pkt.seq_num, cand.frame_hash, now_ms)) {
        res.total_rx_ns = read_ns(hal) - cand.t0_ns;
        return res;
    }

    // Step 9: Physics Plausibility Check
    const NeighborEntry* prior = neighbors.find_const(cand.pkt.pseudonym_id);
    bool plausible = cand.is_scalar
                         ? check_scalar_plausibility(cand.pkt, prior, cfg)
                         : check_physics_plausibility(cand.pkt, prior, cfg);
    if (!plausible) {
        res.total_rx_ns = read_ns(hal) - cand.t0_ns;
        return res;
    }

    // Step 10: Alert Output & Verified Track Update
    NeighborEntry* e = neighbors.upsert_or_alloc(cand.pkt.pseudonym_id, now_ms);
    commit_verified_entry(e, cand.pkt, now_ms, cand.dist_m, cand.d_thresh_m);
    exact_ring.record(cand.pkt.pseudonym_id, cand.pkt.seq_num, cand.frame_hash, now_ms);

    AlertLevel lvl = level_from_tcpa(cand.tcpa_s);
    res.triggered = true;
    res.level = lvl;
    res.peer_id = cand.pkt.pseudonym_id;
    res.tcpa_s = cand.tcpa_s;
    res.dcpa_m = cand.dcpa_m;

    if (hal.alert_trigger) {
        hal.alert_trigger(hal.user_ctx, lvl, cand.pkt.pseudonym_id, cand.tcpa_s, cand.dcpa_m);
    }

    if (!cand.is_scalar) {
        enqueue_verified_relay(cand.pkt, cfg, relay_ring, relay_queue);
    }
    res.total_rx_ns = read_ns(hal) - cand.t0_ns;
    return res;
}

RxAlertResult process_rx_packet(
    const V2VPacket& pkt,
    uint32_t now_ms,
    uint32_t self_id,
    const HostKinematicState& host,
    const ScalarUwbCache& uwb_cache,
    const V2VConfig& cfg,
    const V2VHalOps& hal,
    NeighborTable& neighbors,
    ExactFrameRing& exact_ring,
    TtlRelayRing& relay_ring,
    NegativeCryptoCache& neg_cache,
    CongestionController& congestion,
    RelayQueue& relay_queue) {

    RxHotpathCandidate cand = evaluate_rx_hotpath(
        pkt, now_ms, self_id, host, uwb_cache, cfg, hal,
        neighbors, exact_ring, relay_ring, neg_cache, congestion);
    if (!cand.needs_verify) {
        return cand.immediate_result;
    }
    bool sig_ok = hal.crypto_verify_ecdsa ? hal.crypto_verify_ecdsa(hal.user_ctx, &cand.pkt) : false;
    return finalize_rx_verified(
        cand, sig_ok, now_ms, cfg, hal, neighbors, exact_ring, relay_ring, neg_cache, relay_queue);
}

} // namespace v2v
