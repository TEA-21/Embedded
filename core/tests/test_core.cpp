#include "malloc_trap.hpp"
#include "sim_hal.hpp"
#include "v2v_engine.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace v2v;
using namespace v2v_sim;

namespace {

constexpr int32_t kBaseLatE7 = 129716000; // ~12.9716 deg N
constexpr int32_t kBaseLonE7 = 775946000; // ~77.5946 deg E
constexpr int32_t kBaseAltCm = 92000;     // 920 m

int32_t enu_to_lat_e7(double y_m) {
    return kBaseLatE7 + static_cast<int32_t>(std::llround((y_m / kEarthRadiusM) * kRadToDeg * 1e7));
}

int32_t enu_to_lon_e7(double x_m) {
    double cos_lat0 = std::cos(static_cast<double>(kBaseLatE7) * 1e-7 * kDegToRad);
    return kBaseLonE7 + static_cast<int32_t>(std::llround((x_m / (kEarthRadiusM * cos_lat0)) * kRadToDeg * 1e7));
}

VectorSample make_sample(uint32_t ts_ms, double x_m, double y_m, double z_m,
                         double vx, double vy, int16_t yaw_mrads = 0,
                         int16_t ax_cms2 = 0, uint16_t hdop_cm = 120) {
    VectorSample s{};
    s.lat_e7 = enu_to_lat_e7(y_m);
    s.lon_e7 = enu_to_lon_e7(x_m);
    s.alt_cm = kBaseAltCm + static_cast<int32_t>(std::llround(z_m * 100.0));
    s.baro_alt_cm = s.alt_cm;
    s.gnss_vx_cms = static_cast<int16_t>(std::llround(vx * 100.0));
    s.gnss_vy_cms = static_cast<int16_t>(std::llround(vy * 100.0));
    s.hdop_cm = hdop_cm;
    s.vdop_cm = 180;
    s.gnss_valid = true;
    s.baro_valid = true;
    s.accel_long_cms2 = ax_cms2;
    s.accel_z_cms2 = 0;
    s.yaw_rate_mrads = yaw_mrads;
    s.status_flags = 0;
    s.timestamp_ms = ts_ms;
    return s;
}

V2VPacket make_pkt(uint32_t id, uint16_t seq, uint32_t ts_ms,
                   double x_m, double y_m, double z_m,
                   double vx, double vy, double vz = 0.0,
                   int16_t yaw_mrads = 0, bool scalar = false, bool ttl = false,
                   uint8_t status = 0, bool sign = true) {
    V2VPacket p{};
    p.version_flags = pack_version_flags(kProtocolVersion, scalar, ttl);
    p.pseudonym_id = id;
    p.seq_num = seq;
    p.timestamp_ms = ts_ms;
    p.lat_e7 = scalar ? 0 : enu_to_lat_e7(y_m);
    p.lon_e7 = scalar ? 0 : enu_to_lon_e7(x_m);
    p.alt_cm = kBaseAltCm + static_cast<int32_t>(std::llround(z_m * 100.0));
    p.vx_cms = static_cast<int16_t>(std::llround(vx * 100.0));
    p.vy_cms = scalar ? 0 : static_cast<int16_t>(std::llround(vy * 100.0));
    p.vz_cms = static_cast<int16_t>(std::llround(vz * 100.0));
    p.yaw_rate_mrads = yaw_mrads;
    p.accel_cms2 = 0;
    p.hdop_cm = 120;
    p.dim_dm = pack_dim_dm(45, 18);
    p.status_flags = status;
    if (sign) {
        sim_hal_sign_packet(id, &p);
    }
    return p;
}

void test_packet_and_canonical_signing() {
    uint16_t d = pack_dim_dm(45, 18);
    assert(unpack_length_dm(d) == 45);
    assert(unpack_width_dm(d) == 18);

    V2VPacket p = make_pkt(0x12345678u, 7, 1000, 10.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0, false, true, 0, true);
    assert(pkt_has_ttl(p.version_flags));
    assert(sim_hal_verify_packet(&p));

    // Clearing TTL bit must preserve signature validity
    p.version_flags &= static_cast<uint8_t>(~kFlagTtlRelay);
    assert(!pkt_has_ttl(p.version_flags));
    assert(sim_hal_verify_packet(&p));
}

void test_ekf_cold_start_and_ccw_yaw() {
    LightweightEkf ekf;
    ekf.reset();
    V2VConfig cfg{};
    // Stationary start with huge longitudinal accel should NOT inject bogus velocity
    for (uint32_t t = 100; t <= 500; t += 10) {
        VectorSample s = make_sample(t, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 500);
        ekf.step(s, cfg);
    }
    assert(std::hypot(ekf.state().vx_mps, ekf.state().vy_mps) < 0.5f);

    // Moving East (+X), +yaw_rate_mrads -> CCW toward North (+Y)
    ekf.reset();
    ekf.step(make_sample(1000, 0.0, 0.0, 0.0, 10.0, 0.0, 500), cfg);
    float th0 = ekf.state().theta_enu_rad;
    for (uint32_t t = 1010; t <= 1100; t += 10) {
        VectorSample s = make_sample(t, 0.0, 0.0, 0.0, 10.0, 0.0, 500);
        s.gnss_valid = false;
        ekf.step(s, cfg);
    }
    assert(ekf.state().theta_enu_rad > th0);
}

void test_ground_switchback_and_highway_dthresh() {
    V2VEngine eng;
    SimHalState hal_st;
    V2VHalOps hal_ops;
    sim_hal_init(&hal_st, &hal_ops);
    V2VConfig cfg{};
    eng.init(1, cfg, hal_ops);

    hal_st.sim_now_ms = 1000;
    hal_st.sim_now_us = 1000000ULL;
    eng.step_sensors(make_sample(1000, 0.0, 0.0, 0.0, 22.22, 0.0));

    // Switchback: |z| = 15 m > 7 m -> dropped before Step 7/8
    V2VPacket sw = make_pkt(2, 0, 1000, 30.0, 0.0, 15.0, -22.22, 0.0);
    RxAlertResult r1 = eng.on_rx(sw, 1000);
    assert(!r1.triggered && !r1.ecdsa_called);

    // Highway head-on: 120 m away, closing at 44.44 m/s -> D_thresh = 44.44*4 + 20 = 197.76 m -> triggers!
    V2VPacket hw = make_pkt(3, 0, 1000, 120.0, 0.0, 0.0, -22.22, 0.0);
    RxAlertResult r2 = eng.on_rx(hw, 1000);
    assert(r2.triggered && r2.ecdsa_called);
}

void test_ctrv_turn_in_and_drone_3d() {
    V2VEngine eng;
    SimHalState hal_st;
    V2VHalOps hal_ops;
    sim_hal_init(&hal_st, &hal_ops);
    V2VConfig cfg{};
    eng.init(10, cfg, hal_ops);

    hal_st.sim_now_ms = 2000;
    hal_st.sim_now_us = 2000000ULL;
    // Host at (51.4, 20) moving West at 10 m/s
    eng.step_sensors(make_sample(2000, 51.4, 20.0, 0.0, -10.0, 0.0));
    // Peer at (0, 0) moving East at 10 m/s turning CCW at 0.5 rad/s (20m radius)
    V2VPacket turn = make_pkt(20, 0, 2000, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 500);
    RxAlertResult r = eng.on_rx(turn, 2000);
    assert(r.triggered && r.ecdsa_called);

    // Drone 3D mode: 4m z-sep triggers, 15m z-sep does not
    V2VConfig dcfg{};
    dcfg.drone_3d_mode = 1;
    dcfg.a_max_mps2 = 25.0f;
    eng.init(10, dcfg, hal_ops);
    eng.step_sensors(make_sample(3000, -30.0, 0.0, 50.0, 15.0, 0.0));

    V2VPacket d_safe = make_pkt(21, 0, 3000, 0.0, -30.0, 65.0, 0.0, 15.0);
    RxAlertResult rs = eng.on_rx(d_safe, 3000);
    assert(!rs.triggered && !rs.ecdsa_called);

    V2VPacket d_hit = make_pkt(22, 0, 3000, 0.0, -30.0, 54.0, 0.0, 15.0);
    RxAlertResult rh = eng.on_rx(d_hit, 3000);
    assert(rh.triggered && rh.ecdsa_called);
}

void test_scalar_uwb_mode() {
    V2VEngine eng;
    SimHalState hal_st;
    V2VHalOps hal_ops;
    sim_hal_init(&hal_st, &hal_ops);
    V2VConfig cfg{};
    eng.init(1, cfg, hal_ops);
    eng.step_sensors(make_sample(1000, 0.0, 0.0, 0.0, 5.0, 0.0));

    // Scalar packet without UWB reading -> no alert, logs presence
    V2VPacket sp0 = make_pkt(55, 0, 1000, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0, true);
    RxAlertResult r0 = eng.on_rx(sp0, 1000);
    assert(!r0.triggered && !r0.ecdsa_called);
    assert(eng.neighbors().find_const(55) != nullptr);

    // Add closing UWB sample -> triggers Step 8 + Step 9 + alert
    ScalarUwbSample uwb{55, 10.0f, -5.0f, 0.2f, 1100};
    eng.step_uwb(uwb);
    V2VPacket sp1 = make_pkt(55, 1, 1100, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0, true);
    RxAlertResult r1 = eng.on_rx(sp1, 1100);
    assert(r1.triggered && r1.ecdsa_called);
}

void test_neighbor_table_and_security() {
    NeighborTable nt;
    nt.reset();
    for (uint32_t i = 1; i <= static_cast<uint32_t>(NeighborTable::kMaxEntries + 3); ++i) {
        NeighborEntry* e = nt.upsert_or_alloc(i, 1000 + i);
        e->distance_m = static_cast<float>(i);
        e->d_thresh_m = 100.0f;
    }
    assert(nt.active_count(1000 + static_cast<uint32_t>(NeighborTable::kMaxEntries + 3)) ==
           NeighborTable::kMaxEntries);
    // Unconditional 1500ms TTL eviction
    nt.evict_expired(2600);
    assert(nt.active_count(2600) == 0);
    for (int i = 0; i < NeighborTable::kMaxEntries; ++i) {
        assert(!nt.entries()[i].occupied);
        assert(nt.entries()[i].pseudonym_id == 0);
    }

    // Security: zero soft_* replay poisoning, uint16 wraparound, unsigned/teleport/spoof rejection
    V2VEngine eng;
    SimHalState hal_st;
    V2VHalOps hal_ops;
    sim_hal_init(&hal_st, &hal_ops);
    V2VConfig cfg{};
    eng.init(1, cfg, hal_ops);
    eng.step_sensors(make_sample(2000, 0.0, 0.0, 0.0, 12.0, 0.0));

    // Attacker sends forged non-threat with seq_num=15
    V2VPacket forged_soft = make_pkt(99, 15, 2000, 200.0, 0.0, 0.0, 12.0, 0.0, 0.0, 0, false, false, 0, false);
    eng.on_rx(forged_soft, 2000);
    // Legit peer 99 with seq_num=0 threatening packet must still pass!
    V2VPacket legit0 = make_pkt(99, 0, 2000, 30.0, 0.0, 0.0, -12.0, 0.0);
    RxAlertResult rl = eng.on_rx(legit0, 2000);
    assert(rl.triggered && eng.has_verified_peer(99, 2000));

    // Replay of seq_num=0 rejected
    RxAlertResult rrep = eng.on_rx(legit0, 2050);
    assert(!rrep.triggered);

    // Teleporting valid-signed packet with seq_num=1 rejected, verified peer intact
    V2VPacket tele2 = make_pkt(99, 1, 2100, 150.0, 0.0, 0.0, -12.0, 0.0);
    RxAlertResult rtele = eng.on_rx(tele2, 2100);
    assert(!rtele.triggered && eng.has_verified_peer(99, 2100));

    // GNSS spoof flag rejected
    V2VPacket spoof = make_pkt(99, 2, 2200, 25.0, 0.0, 0.0, -12.0, 0.0, 0.0, 0, false, false, kStatusGnssSpoof, true);
    assert(!eng.on_rx(spoof, 2200).triggered);

    // uint16 wraparound: advance forward (<32768 per step) to 65535 then 0
    V2VPacket wa = make_pkt(99, 30000, 2100, 28.8, 0.0, 0.0, -12.0, 0.0);
    assert(eng.on_rx(wa, 2100).triggered);
    V2VPacket wb = make_pkt(99, 60000, 2150, 28.2, 0.0, 0.0, -12.0, 0.0);
    assert(eng.on_rx(wb, 2150).triggered);
    V2VPacket w1 = make_pkt(99, 65535, 2200, 27.6, 0.0, 0.0, -12.0, 0.0);
    assert(eng.on_rx(w1, 2200).triggered);
    V2VPacket w2 = make_pkt(99, 0, 2300, 26.4, 0.0, 0.0, -12.0, 0.0);
    assert(eng.on_rx(w2, 2300).triggered);
}

void test_ttl_relay_and_congestion_and_zero_heap() {
    V2VEngine eng;
    SimHalState hal_st;
    V2VHalOps hal_ops;
    sim_hal_init(&hal_st, &hal_ops);
    V2VConfig cfg{};
    cfg.enable_ttl_relay = 1;
    eng.init(1, cfg, hal_ops);
    eng.step_sensors(make_sample(1000, 0.0, 0.0, 0.0, 16.0, 0.0));

    V2VPacket ttl_pkt = make_pkt(77, 1, 1000, 30.0, 0.0, 0.0, -10.0, 0.0, 0.0, 0, false, true);
    assert(eng.on_rx(ttl_pkt, 1000).triggered);

    hal_st.tx_count = 0;
    int32_t sent = eng.poll_tx(1000);
    assert(sent >= 1);
    bool found_relayed = false;
    for (int i = 0; i < hal_st.tx_count; ++i) {
        V2VPacket out_p{};
        std::memcpy(&out_p, hal_st.tx_ring[i].data, 108);
        if (out_p.pseudonym_id == 77) {
            assert(!pkt_has_ttl(out_p.version_flags));
            assert(sim_hal_verify_packet(&out_p));
            found_relayed = true;
        }
    }
    assert(found_relayed);

    // Congestion 20-node check + HotPathAllocGuard zero-heap check
    v2v_test::reset_hot_path_alloc_count();
    {
        v2v_test::HotPathAllocGuard guard;
        for (uint32_t i = 2; i <= 21; ++i) {
            V2VPacket p = make_pkt(i, 0, 1200, 10.0 * i, 16.0, 0.0, 16.0, 0.0);
            eng.on_rx(p, 1200);
        }
        eng.step_sensors(make_sample(1210, 0.0, 0.0, 0.0, 16.0, 0.0));
        eng.poll_tx(1210);
    }
    assert(v2v_test::hot_path_alloc_count() == 0);
    assert(eng.stats(1210).n_active >= 20);
}

void test_high_density_scaling_and_two_phase_api() {
    // 1. 100 unique senders & 5-step TX power ladder (8 -> 14 -> 22 -> 34 -> 35+)
    CongestionController cc;
    cc.reset();
    V2VConfig cfg{};
    cfg.enable_ttl_relay = 1;
    assert(cfg.n_active_power_thresh == 8);
    uint32_t now = 5000;
    for (uint32_t i = 1; i <= 100; ++i) {
        cc.record_sender(i, now);
        uint32_t n = cc.n_active(now);
        assert(n == i);
        int8_t pwr = cc.tx_power_dbm(now, cfg);
        if (n <= 8) {
            assert(pwr == 22);
        } else if (n <= 14) {
            assert(pwr == 14);
        } else if (n <= 22) {
            assert(pwr == 10);
        } else if (n <= 34) {
            assert(pwr == 4);
        } else {
            assert(pwr == 0);
        }
    }
    assert(cc.n_active(now) == 100);

    // 2. 2-phase RX API: steps1_7_ns preserved, duplicate suppression across async window,
    //    negative-cache blocking, verified track commit, and relay enqueue.
    static uint64_t fake_us = 1000000ULL;
    SimHalState hal_st;
    V2VHalOps hal_ops;
    sim_hal_init(&hal_st, &hal_ops);
    hal_ops.now_us = [](void*) -> uint64_t {
        fake_us += 7ULL;
        return fake_us;
    };

    V2VEngine eng;
    eng.init(1, cfg, hal_ops);
    eng.step_sensors(make_sample(1000, 0.0, 0.0, 0.0, 16.0, 0.0));

    V2VPacket threat_pkt = make_pkt(88, 5, 1000, 35.0, 0.0, 0.0, -16.0, 0.0, 0.0, 0, false, true);
    RxHotpathCandidate c1 = eng.evaluate_rx_hotpath(threat_pkt, 1000);
    RxHotpathCandidate c2 = eng.evaluate_rx_hotpath(threat_pkt, 1005);
    assert(c1.needs_verify && !c1.is_relay_only);
    assert(c2.needs_verify && !c2.is_relay_only);
    assert(c1.immediate_result.steps1_7_ns > 0);

    RxAlertResult r1 = eng.finalize_rx_verified(c1, true, 1030);
    assert(r1.triggered && r1.ecdsa_called);
    assert(r1.steps1_7_ns == c1.immediate_result.steps1_7_ns);
    assert(r1.total_rx_ns > r1.steps1_7_ns);
    assert(eng.has_verified_peer(88, 1030));

    // Second identical copy arriving before first finalize completed must be suppressed
    RxAlertResult r2 = eng.finalize_rx_verified(c2, true, 1035);
    assert(!r2.triggered && r2.ecdsa_called);
    assert(eng.stats(1035).alerts_count == 1);

    // Forged threat signature populates negative cache and blocks re-verify
    V2VPacket forged = make_pkt(89, 1, 1040, 35.0, 0.0, 0.0, -16.0, 0.0, 0.0, 0, false, false, 0, false);
    RxHotpathCandidate cf1 = eng.evaluate_rx_hotpath(forged, 1040);
    assert(cf1.needs_verify);
    RxAlertResult rf1 = eng.finalize_rx_verified(cf1, false, 1050);
    assert(!rf1.triggered && rf1.ecdsa_called);
    RxHotpathCandidate cf2 = eng.evaluate_rx_hotpath(forged, 1060);
    assert(!cf2.needs_verify && !cf2.immediate_result.triggered);

    // 3. 2-phase TX API: omitting commit_tx_sent preserves relay; poll_tx returning 0 cleanly on radio_tx failure
    TxPreparedFrame f_beacon{};
    assert(eng.prepare_tx_frame(1060, &f_beacon));
    assert(!f_beacon.is_relay && f_beacon.needs_sign);
    eng.commit_tx_sent(1060, false);

    // Pending relay from peer 88 must remain peeked if commit_tx_sent is omitted (LBT busy abort)
    TxPreparedFrame f_relay1{};
    assert(eng.prepare_tx_frame(1060, &f_relay1));
    assert(f_relay1.is_relay && !f_relay1.needs_sign && f_relay1.pkt.pseudonym_id == 88);
    assert(!pkt_has_ttl(f_relay1.pkt.version_flags));
    TxPreparedFrame f_relay2{};
    assert(eng.prepare_tx_frame(1070, &f_relay2));
    assert(f_relay2.is_relay && f_relay2.pkt.pseudonym_id == 88);

    // poll_tx must abort cleanly without hanging when radio_tx fails, keeping relay queued
    auto orig_radio_tx = hal_ops.radio_tx;
    hal_ops.radio_tx = [](void*, const uint8_t*, uint16_t, int8_t) -> bool { return false; };
    eng.set_config(cfg);
    V2VEngine eng_fail;
    eng_fail.init(1, cfg, hal_ops);
    eng_fail.step_sensors(make_sample(1000, 0.0, 0.0, 0.0, 16.0, 0.0));
    assert(eng_fail.on_rx(threat_pkt, 1000).triggered);
    assert(eng_fail.poll_tx(1000) == 0);
    TxPreparedFrame beacon_still{};
    assert(eng_fail.prepare_tx_frame(1005, &beacon_still) && !beacon_still.is_relay);
    eng_fail.commit_tx_sent(1005, false);
    TxPreparedFrame relay_still{};
    assert(eng_fail.prepare_tx_frame(1005, &relay_still) && relay_still.is_relay);
    hal_ops.radio_tx = orig_radio_tx;

    eng.commit_tx_sent(1070, true);
    TxPreparedFrame f_none{};
    assert(!eng.prepare_tx_frame(1070, &f_none));

    // 4. Zero heap allocations across 100-peer burst
    v2v_test::reset_hot_path_alloc_count();
    {
        v2v_test::HotPathAllocGuard guard;
        for (uint32_t i = 200; i < 300; ++i) {
            V2VPacket p = make_pkt(i, 0, 1200, 15.0 + static_cast<double>(i - 200), 16.0, 0.0, 16.0, 0.0);
            RxHotpathCandidate cand = eng.evaluate_rx_hotpath(p, 1200);
            if (cand.needs_verify) {
                (void)eng.finalize_rx_verified(cand, true, 1200);
            }
        }
        eng.step_sensors(make_sample(1210, 0.0, 0.0, 0.0, 16.0, 0.0));
        (void)eng.poll_tx(1210);
    }
    assert(v2v_test::hot_path_alloc_count() == 0);
    assert(eng.stats(1210).n_active >= 100);
}

} // namespace

int main() {
    test_packet_and_canonical_signing();
    test_ekf_cold_start_and_ccw_yaw();
    test_ground_switchback_and_highway_dthresh();
    test_ctrv_turn_in_and_drone_3d();
    test_scalar_uwb_mode();
    test_neighbor_table_and_security();
    test_ttl_relay_and_congestion_and_zero_heap();
    test_high_density_scaling_and_two_phase_api();

    // Verify malloc_trap actually catches intentional malloc/calloc/realloc allocations
    v2v_test::reset_hot_path_alloc_count();
    {
        v2v_test::HotPathAllocGuard guard;
        void* volatile p = std::malloc(16);
        std::free(p);
    }
    assert(v2v_test::hot_path_alloc_count() > 0);

    v2v_test::reset_hot_path_alloc_count();
    {
        v2v_test::HotPathAllocGuard guard;
        void* volatile p = std::calloc(2, 8);
        std::free(p);
    }
    assert(v2v_test::hot_path_alloc_count() > 0);

    v2v_test::reset_hot_path_alloc_count();
    {
        void* p = std::malloc(8);
        v2v_test::HotPathAllocGuard guard;
        void* volatile q = std::realloc(p, 32);
        std::free(q ? q : p);
    }
    assert(v2v_test::hot_path_alloc_count() > 0);
    v2v_test::reset_hot_path_alloc_count();

    std::printf("ALL_TEST_CORE_PASSED\n");
    return 0;
}
