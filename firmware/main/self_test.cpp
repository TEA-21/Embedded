#include "self_test.hpp"

#include "esp32_hal.hpp"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "v2v_engine.hpp"

#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

constexpr uint32_t kHostId = 0x10000001U;
constexpr uint32_t kPeerId = 0x20000002U;
constexpr int32_t kBaseLatE7 = 129716000;
constexpr int32_t kBaseLonE7 = 775946000;
constexpr int32_t kBaseAltCm = 92000;
constexpr double kEarthRadiusM = 6371000.0;
constexpr double kRadToDeg = 57.2957795130823208768;
constexpr double kDegToRad = 0.01745329251994329577;

struct LoopbackCapture {
    uint32_t count = 0;
    uint16_t last_len = 0;
    int8_t last_power = 0;
    uint8_t last_frame[108]{};
};

LoopbackCapture g_loopback{};

bool loopback_radio_tx(void* /*ctx*/, const uint8_t* data, uint16_t len, int8_t tx_power_dbm) {
    if (!data || len != 108) {
        return false;
    }
    ++g_loopback.count;
    g_loopback.last_len = len;
    g_loopback.last_power = tx_power_dbm;
    std::memcpy(g_loopback.last_frame, data, 108);
    return true;
}

void write_le_u32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}

void write_le_u16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

int32_t offset_lon_e7(int32_t lat0_e7, int32_t lon0_e7, double east_m) {
    double lat0_rad = (static_cast<double>(lat0_e7) * 1e-7) * kDegToRad;
    double dlon_deg = (east_m / (kEarthRadiusM * std::cos(lat0_rad))) * kRadToDeg;
    return lon0_e7 + static_cast<int32_t>(std::llround(dlon_deg * 1e7));
}

bool check(bool cond, const char* label) {
    if (!cond) {
        std::printf("FAIL: %s\n", label);
        return false;
    }
    std::printf("PASS: %s\n", label);
    return true;
}

bool test_mbedtls_ecdsa(v2v_esp32::CryptoAteccMbedtls& crypto) {
    bool ok = true;
    ok &= check(crypto.init(v2v_esp32::CryptoBackend::MbedTls), "crypto.init(MbedTls)");
    int64_t t0 = esp_timer_get_time();
    ok &= check(crypto.generate_ephemeral_keypair(kHostId), "crypto.generate_ephemeral_keypair(host)");
    int64_t t_kg = esp_timer_get_time() - t0;

    v2v::V2VPacket pkt{};
    pkt.version_flags = v2v::pack_version_flags(1, false, true);
    pkt.pseudonym_id = kHostId;
    pkt.seq_num = 1;
    pkt.timestamp_ms = 10000U;
    pkt.lat_e7 = kBaseLatE7;
    pkt.lon_e7 = kBaseLonE7;

    uint32_t heap_before_first = esp_get_free_heap_size();
    int64_t ts0 = esp_timer_get_time();
    bool first_sign_ok = crypto.sign_packet(kHostId, &pkt);
    int64_t t_sign = esp_timer_get_time() - ts0;

    int64_t tv0 = esp_timer_get_time();
    bool first_verify_ok = crypto.verify_packet(&pkt);
    int64_t t_verify = esp_timer_get_time() - tv0;
    uint32_t heap_after_first = esp_get_free_heap_size();
    int32_t first_heap_delta =
        static_cast<int32_t>(heap_before_first) - static_cast<int32_t>(heap_after_first);

    ok &= check(first_sign_ok, "ecdsa sign canonical slice");
    ok &= check(first_verify_ok, "ecdsa verify valid signature");
    ok &= check(first_heap_delta == 0, "pre-warmed first P-256 sign+verify zero heap delta");

    // Repeated short-lock/lock-free MbedTls helpers must also retain 0 heap delta.
    uint8_t priv_d[32]{};
    uint8_t pub_65[65]{};
    ok &= check(crypto.snapshot_local_privkey(priv_d), "snapshot_local_privkey");
    ok &= check(crypto.lookup_peer_pubkey(kHostId, pub_65), "lookup_peer_pubkey(host)");
    uint32_t heap_before_rep = esp_get_free_heap_size();
    bool rep_ok = true;
    for (int i = 0; i < 3; ++i) {
        pkt.seq_num = static_cast<uint16_t>(10 + i);
        rep_ok &= crypto.sign_packet_mbedtls_with_privkey(kHostId, priv_d, &pkt);
        rep_ok &= crypto.verify_packet_mbedtls_with_pubkey(&pkt, pub_65);
    }
    uint32_t heap_after_rep = esp_get_free_heap_size();
    int32_t rep_heap_delta =
        static_cast<int32_t>(heap_before_rep) - static_cast<int32_t>(heap_after_rep);
    ok &= check(rep_ok && rep_heap_delta == 0,
                "repeated lock-free P-256 sign+verify zero heap delta");
    pkt.seq_num = 1;
    ok &= check(crypto.sign_packet(kHostId, &pkt), "re-sign seq=1 after repeated check");

    // Clearing TTL relay bit 5 must keep signature valid
    pkt.version_flags &= static_cast<uint8_t>(~v2v::kFlagTtlRelay);
    ok &= check(crypto.verify_packet(&pkt), "ecdsa verify with TTL bit cleared");

    // 1-bit payload tamper must fail verify
    pkt.seq_num ^= 1U;
    ok &= check(!crypto.verify_packet(&pkt), "ecdsa reject 1-bit payload tamper");
    pkt.seq_num ^= 1U;

    // Pseudonym rotation: evict old ID, generate/register new ID
    uint8_t new_pub[65]{};
    ok &= check(crypto.rotate_local_keypair(kHostId, kHostId + 1U, new_pub), "rotate_local_keypair(host -> host+1)");
    ok &= check(!crypto.verify_packet(&pkt), "rotated old pseudonym rejected");
    v2v::V2VPacket rot_pkt = pkt;
    rot_pkt.pseudonym_id = kHostId + 1U;
    ok &= check(crypto.sign_packet(rot_pkt.pseudonym_id, &rot_pkt), "sign with rotated pseudonym");
    ok &= check(crypto.verify_packet(&rot_pkt), "verify with rotated pseudonym");

    std::printf("INFO: P-256 keygen=%" PRId64 " us, sign=%" PRId64 " us, verify=%" PRId64 " us\n",
                t_kg, t_sign, t_verify);
    return ok;
}

bool test_engine_pipeline(v2v_esp32::Esp32HalContext& ctx, v2v::V2VHalOps& ops) {
    bool ok = true;
    static v2v_esp32::CryptoAteccMbedtls peer_crypto;
    uint8_t peer_pub[65]{};
    ok &= check(peer_crypto.init(v2v_esp32::CryptoBackend::MbedTls), "peer_crypto.init");
    ok &= check(peer_crypto.generate_ephemeral_keypair(kPeerId, peer_pub), "peer_crypto.generate_ephemeral_keypair");
    ok &= check(ctx.crypto.register_peer_pubkey(kPeerId, peer_pub), "ctx.crypto.register_peer_pubkey");

    static v2v::V2VEngine engine;
    v2v::V2VConfig cfg{};
    engine.init(kHostId, cfg, ops);

    // Warm up EKF with 5 samples at 100 Hz moving East at 15 m/s
    uint32_t sim_ms = 10000U;
    for (int i = 0; i < 5; ++i) {
        v2v::VectorSample s{};
        s.timestamp_ms = sim_ms + static_cast<uint32_t>(i * 10);
        s.lat_e7 = kBaseLatE7;
        s.lon_e7 = offset_lon_e7(kBaseLatE7, kBaseLonE7, 0.15 * i);
        s.alt_cm = kBaseAltCm;
        s.gnss_vx_cms = 1500;
        s.gnss_vy_cms = 0;
        s.hdop_cm = 100;
        s.vdop_cm = 150;
        s.gnss_valid = true;
        s.baro_alt_cm = kBaseAltCm;
        s.baro_valid = true;
        engine.step_sensors(s);
    }

    sim_ms = 10050U;
    g_loopback = LoopbackCapture{};
    int32_t tx_n = engine.poll_tx(sim_ms);
    ok &= check(tx_n >= 1 && g_loopback.count >= 1 && g_loopback.last_len == 108,
                "engine.poll_tx signed 108B frame loopback");

    const v2v::HostKinematicState& host = engine.host_state();
    int32_t host_lon_e7 = offset_lon_e7(host.lat0_e7, host.lon0_e7, static_cast<double>(host.px_m));

    // 1. Non-threat diverging peer frame: must skip ECDSA and allocate 0 heap
    v2v::V2VPacket non_threat{};
    non_threat.version_flags = v2v::pack_version_flags(1, false, false);
    non_threat.pseudonym_id = kPeerId;
    non_threat.seq_num = 1;
    non_threat.timestamp_ms = sim_ms;
    non_threat.lat_e7 = host.lat0_e7;
    non_threat.lon_e7 = offset_lon_e7(host.lat0_e7, host_lon_e7, 50.0);
    non_threat.alt_cm = kBaseAltCm;
    non_threat.vx_cms = 2000; // moving away East faster than host
    non_threat.hdop_cm = 100;
    non_threat.dim_dm = v2v::pack_dim_dm(45, 18);

    uint32_t heap_before = esp_get_free_heap_size();
    v2v::RxAlertResult r_nt = engine.on_rx(non_threat, sim_ms);
    uint32_t heap_after = esp_get_free_heap_size();
    int32_t heap_delta = static_cast<int32_t>(heap_before) - static_cast<int32_t>(heap_after);
    ok &= check(!r_nt.triggered && !r_nt.ecdsa_called && engine.stats(sim_ms).ecdsa_calls == 0,
                "non-threat skips ECDSA");
    ok &= check(heap_delta == 0, "non-threat Steps 1-7 zero heap delta");
    std::printf("INFO: non-threat steps1_7_ns=%" PRIu64 ", heap_delta=%" PRId32 "\n",
                r_nt.steps1_7_ns, heap_delta);

    // 2. Real P-256 signed closing threat peer frame (~25 m East, 15 m/s West -> t_cpa ~ 0.83 s)
    v2v::V2VPacket threat{};
    threat.version_flags = v2v::pack_version_flags(1, false, false);
    threat.pseudonym_id = kPeerId;
    threat.seq_num = 2;
    threat.timestamp_ms = sim_ms;
    threat.lat_e7 = host.lat0_e7;
    threat.lon_e7 = offset_lon_e7(host.lat0_e7, host_lon_e7, 25.0);
    threat.alt_cm = kBaseAltCm;
    threat.vx_cms = -1500;
    threat.hdop_cm = 100;
    threat.dim_dm = v2v::pack_dim_dm(45, 18);
    ok &= check(peer_crypto.sign_packet(kPeerId, &threat), "peer sign closing threat");

    v2v::RxAlertResult r_th = engine.on_rx(threat, sim_ms);
    ok &= check(r_th.triggered && r_th.ecdsa_called && engine.stats(sim_ms).ecdsa_calls == 1,
                "signed closing threat triggers alert via real P-256");
    std::printf("INFO: threat steps1_7_ns=%" PRIu64 ", total_rx_ns=%" PRIu64 ", tcpa=%.2f s, dcpa=%.2f m\n",
                r_th.steps1_7_ns, r_th.total_rx_ns, static_cast<double>(r_th.tcpa_s), static_cast<double>(r_th.dcpa_m));

    // 3. Forged-signature threat + duplicate flood (negative-crypto-cache check)
    v2v::V2VPacket forged = threat;
    forged.seq_num = 3;
    forged.timestamp_ms = sim_ms + 50U;
    forged.signature[0] ^= 0xFF;

    uint32_t rx_ms_forged = sim_ms + 50U;
    v2v::RxAlertResult r_f1 = engine.on_rx(forged, rx_ms_forged);
    uint64_t calls_after_f1 = engine.stats(rx_ms_forged).ecdsa_calls;
    ok &= check(!r_f1.triggered && calls_after_f1 == 2, "forged threat rejected and cached");

    v2v::RxAlertResult r_f2 = engine.on_rx(forged, rx_ms_forged + 20U);
    ok &= check(!r_f2.triggered && !r_f2.ecdsa_called && engine.stats(rx_ms_forged + 20U).ecdsa_calls == calls_after_f1,
                "negative-crypto-cache blocks duplicate forged flood");

    // 4. Stale replay rejected
    v2v::V2VPacket stale = threat;
    v2v::RxAlertResult r_stale = engine.on_rx(stale, sim_ms + 600U);
    ok &= check(!r_stale.triggered && !r_stale.ecdsa_called && engine.stats(sim_ms + 600U).ecdsa_calls == calls_after_f1,
                "stale replay rejected without ECDSA");

    // 5. Valid-signed teleporting ghost (65 m jump in 100 ms, within D_thresh=140m & t_cpa=3.0s)
    v2v::V2VPacket ghost = threat;
    ghost.seq_num = 4;
    ghost.timestamp_ms = sim_ms + 100U;
    ghost.lon_e7 = offset_lon_e7(host.lat0_e7, host_lon_e7, 90.0);
    ok &= check(peer_crypto.sign_packet(kPeerId, &ghost), "peer sign teleport ghost");
    v2v::RxAlertResult r_gh = engine.on_rx(ghost, sim_ms + 100U);
    ok &= check(!r_gh.triggered && r_gh.ecdsa_called && engine.stats(sim_ms + 100U).ecdsa_calls == calls_after_f1 + 1,
                "teleporting ghost rejected at Step 9 plausibility");

    // 6. 2-phase non-blocking RX API (evaluate_rx_hotpath -> external P-256 verify -> finalize_rx_verified)
    const uint32_t rx_ms_2p = sim_ms + 150U;
    v2v::V2VPacket threat_2p = threat;
    threat_2p.seq_num = 5;
    threat_2p.timestamp_ms = rx_ms_2p;
    ok &= check(peer_crypto.sign_packet(kPeerId, &threat_2p), "peer sign 2-phase closing threat");

    v2v::RxHotpathCandidate cand_ok = engine.evaluate_rx_hotpath(threat_2p, rx_ms_2p);
    ok &= check(cand_ok.needs_verify && !cand_ok.is_relay_only,
                "2-phase evaluate_rx_hotpath flags closing threat for verify");
    uint8_t lookup_pub[65]{};
    bool found_peer = ctx.crypto.lookup_peer_pubkey(cand_ok.pkt.pseudonym_id, lookup_pub);
    bool sig_2p_ok = found_peer &&
                     ctx.crypto.verify_packet_mbedtls_with_pubkey(&cand_ok.pkt, lookup_pub);
    v2v::RxAlertResult r_2p = engine.finalize_rx_verified(cand_ok, sig_2p_ok, rx_ms_2p);
    ok &= check(sig_2p_ok && r_2p.triggered && r_2p.ecdsa_called,
                "2-phase finalize_rx_verified triggers real P-256 alert");

    // Forged 2-phase packet rejected and cached in negative cache
    v2v::V2VPacket forged_2p = threat_2p;
    forged_2p.seq_num = 6;
    forged_2p.timestamp_ms = rx_ms_2p + 50U;
    forged_2p.signature[0] ^= 0x55;
    v2v::RxHotpathCandidate cand_bad = engine.evaluate_rx_hotpath(forged_2p, rx_ms_2p + 50U);
    bool sig_2p_bad = ctx.crypto.verify_packet(&cand_bad.pkt);
    v2v::RxAlertResult r_2p_bad = engine.finalize_rx_verified(cand_bad, sig_2p_bad, rx_ms_2p + 50U);
    ok &= check(cand_bad.needs_verify && !sig_2p_bad && !r_2p_bad.triggered && r_2p_bad.ecdsa_called,
                "2-phase forged signature rejected");
    v2v::RxHotpathCandidate cand_cached = engine.evaluate_rx_hotpath(forged_2p, rx_ms_2p + 70U);
    ok &= check(!cand_cached.needs_verify,
                "2-phase forged duplicate blocked by negative cache");

    // 7. 2-phase non-blocking TX API (prepare_tx_frame -> lock-free sign -> commit_tx_sent)
    const uint32_t tx_ms_2p = sim_ms + 400U;
    v2v::TxPreparedFrame tx_frame{};
    ok &= check(engine.prepare_tx_frame(tx_ms_2p, &tx_frame) &&
                    tx_frame.needs_sign && !tx_frame.is_relay,
                "2-phase prepare_tx_frame produces unsigned beacon");
    uint8_t host_priv[32]{};
    uint8_t host_pub[65]{};
    ok &= check(ctx.crypto.snapshot_local_privkey(host_priv) &&
                    ctx.crypto.get_local_pubkey(host_pub),
                "snapshot host privkey + get_local_pubkey");
    ok &= check(ctx.crypto.sign_packet_mbedtls_with_privkey(
                    tx_frame.pkt.pseudonym_id, host_priv, &tx_frame.pkt),
                "2-phase lock-free P-256 TX sign");
    ok &= check(sizeof(tx_frame.pkt) == 108U &&
                    ctx.crypto.verify_packet_mbedtls_with_pubkey(&tx_frame.pkt, host_pub),
                "2-phase signed 108B TX frame verifies against host pubkey");
    engine.commit_tx_sent(tx_ms_2p, tx_frame.is_relay);

    // 8. 64-peer neighbor table & 64-peer CryptoAteccMbedtls capacity smoke check
    const uint32_t dense_ms = tx_ms_2p + 100U;
    ok &= check(peer_crypto.init(v2v_esp32::CryptoBackend::MbedTls), "peer_crypto re-init for 64-peer test");
    bool crypto_64_ok = true;
    uint8_t synth_pub[65]{};
    synth_pub[0] = 0x04;
    for (uint32_t i = 0; i < 64U; ++i) {
        synth_pub[1] = static_cast<uint8_t>(i + 1U);
        synth_pub[64] = static_cast<uint8_t>(0xA0U + i);
        crypto_64_ok &= peer_crypto.register_peer_pubkey(0x70000000U + i, synth_pub);
    }
    synth_pub[1] = 0xFF;
    const bool crypto_65_rejected = !peer_crypto.register_peer_pubkey(0x70000040U, synth_pub);
    ok &= check(crypto_64_ok && crypto_65_rejected,
                "CryptoAteccMbedtls 64-peer capacity + 65th rejected");

    for (uint32_t i = 0; i < 64U; ++i) {
        v2v::V2VPacket p = non_threat;
        p.pseudonym_id = 0x70000000U + i;
        p.seq_num = 1;
        p.timestamp_ms = dense_ms;
        p.lon_e7 = offset_lon_e7(host.lat0_e7, host_lon_e7, 2.0 + 0.5 * static_cast<double>(i));
        (void)engine.on_rx(p, dense_ms);
    }
    int active_neighbors = 0;
    const v2v::NeighborEntry* entries = engine.neighbors().entries();
    for (int i = 0; i < v2v::NeighborTable::kMaxEntries; ++i) {
        if (entries[i].occupied &&
            static_cast<int32_t>(dense_ms - entries[i].last_seen_ms) <= v2v::NeighborTable::kTtlMs) {
            ++active_neighbors;
        }
    }
    ok &= check(active_neighbors == v2v::NeighborTable::kMaxEntries,
                "NeighborTable tracks 64 active peers");

    return ok;
}

bool test_gnss_parser() {
    bool ok = true;
    static v2v_esp32::GnssUartParser parser;
    parser.reset();
    v2v::VectorSample s{};

    const char* body = "GNRMC,120000.00,A,1258.2960,N,07735.6760,E,19.4384,90.0,191226,,,A";
    uint8_t ck = 0;
    for (size_t i = 0; body[i]; ++i) {
        ck ^= static_cast<uint8_t>(body[i]);
    }
    char line[128]{};
    int len = std::snprintf(line, sizeof(line), "$%s*%02X\r\n", body, ck);
    ok &= check(len > 0 && parser.feed_bytes(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(len), &s),
                "GNSS $GNRMC parse");
    ok &= check(s.gnss_valid && std::abs(s.gnss_vx_cms - 1000) < 20, "GNSS $GNRMC East velocity");

    char bad_line[128]{};
    int blen = std::snprintf(bad_line, sizeof(bad_line), "$%s*%02X\r\n", body, static_cast<unsigned>(ck ^ 0xFF));
    ok &= check(blen > 0 && !parser.feed_bytes(reinterpret_cast<const uint8_t*>(bad_line), static_cast<size_t>(blen), &s),
                "GNSS bad checksum rejected");

    uint8_t ubx[100]{};
    ubx[0] = 0xB5; ubx[1] = 0x62; ubx[2] = 0x01; ubx[3] = 0x07;
    write_le_u16(ubx + 4, 92);
    uint8_t* p = ubx + 6;
    write_le_u32(p + 0, 54321U);
    p[20] = 3;
    write_le_u32(p + 24, 775946000U);
    write_le_u32(p + 28, 129716000U);
    write_le_u32(p + 36, 920000U);
    write_le_u32(p + 48, 2000U);
    write_le_u32(p + 52, 15000U);
    write_le_u16(p + 76, 110);
    uint8_t ck_a = 0, ck_b = 0;
    for (int i = 2; i < 98; ++i) {
        ck_a = static_cast<uint8_t>(ck_a + ubx[i]);
        ck_b = static_cast<uint8_t>(ck_b + ck_a);
    }
    ubx[98] = ck_a;
    ubx[99] = ck_b;
    ok &= check(parser.feed_bytes(ubx, sizeof(ubx), &s) && s.timestamp_ms == 54321U && s.gnss_vx_cms == 1500,
                "GNSS UBX NAV-PVT parse");
    return ok;
}

} // namespace

namespace v2v_esp32 {

void run_self_test() {
    static_assert(sizeof(v2v::V2VPacket) == 108, "V2VPacket must be 108 bytes");
    static_assert(sizeof(v2v::V2VEngine) < 65536, "V2VEngine must be < 64 KB");

    std::printf("=== V2V ESP32-S3 QEMU Harness Start ===\n");
    std::printf("INFO: sizeof(V2VPacket)=%u, sizeof(V2VEngine)=%u, free_heap=%" PRIu32 "\n",
                static_cast<unsigned>(sizeof(v2v::V2VPacket)),
                static_cast<unsigned>(sizeof(v2v::V2VEngine)),
                esp_get_free_heap_size());

    static Esp32HalContext ctx{};
    v2v::V2VHalOps ops{};
    esp32_hal_bind(&ctx, &ops);
    ops.radio_tx = &loopback_radio_tx;

    bool all_ok = true;
    all_ok &= test_mbedtls_ecdsa(ctx.crypto);
    all_ok &= test_engine_pipeline(ctx, ops);
    all_ok &= test_gnss_parser();

    if (all_ok) {
        std::printf("=== V2V_ESP32S3_QEMU_ALL_PASSED ===\n");
    } else {
        std::printf("=== V2V_ESP32S3_QEMU_FAILED ===\n");
    }
    std::fflush(stdout);

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

} // namespace v2v_esp32
