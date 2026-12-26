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

    int64_t ts0 = esp_timer_get_time();
    ok &= check(crypto.sign_packet(kHostId, &pkt), "ecdsa sign canonical slice");
    int64_t t_sign = esp_timer_get_time() - ts0;

    int64_t tv0 = esp_timer_get_time();
    ok &= check(crypto.verify_packet(&pkt), "ecdsa verify valid signature");
    int64_t t_verify = esp_timer_get_time() - tv0;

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
    v2v_esp32::CryptoAteccMbedtls peer_crypto;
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
