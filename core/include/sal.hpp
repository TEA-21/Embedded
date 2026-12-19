#pragma once

#include <cstdint>

namespace v2v {

enum class SensorMode : uint8_t {
    Vector3D = 0,
    ScalarUWB = 1,
};

struct VectorSample {
    int32_t lat_e7;
    int32_t lon_e7;
    int32_t alt_cm;
    int16_t gnss_vx_cms;
    int16_t gnss_vy_cms;
    uint16_t hdop_cm;
    uint16_t vdop_cm;
    bool gnss_valid;
    int16_t accel_long_cms2;
    int16_t accel_z_cms2;
    int16_t yaw_rate_mrads;
    int32_t baro_alt_cm;
    bool baro_valid;
    uint8_t status_flags;
    uint32_t timestamp_ms;
};

struct ScalarUwbSample {
    uint32_t peer_id;
    float range_m;
    float range_rate_mps;
    float range_std_m;
    uint32_t timestamp_ms;
};

struct HostKinematicState {
    SensorMode mode;
    bool valid;
    int32_t lat0_e7;
    int32_t lon0_e7;
    int32_t alt0_cm;
    float px_m;
    float py_m;
    float pz_m;
    float vx_mps;
    float vy_mps;
    float vz_mps;
    float theta_enu_rad;
    float yaw_rate_rads;
    float accel_long_mps2;
    uint16_t fused_hdop_cm;
    uint8_t status_flags;
    uint32_t timestamp_ms;
};

class ScalarUwbCache {
public:
    static constexpr int kMaxSlots = 8;

    void reset();
    void upsert(const ScalarUwbSample& sample);
    bool find_fresh(uint32_t peer_id, uint32_t now_ms, ScalarUwbSample* out) const;

private:
    struct Slot {
        bool occupied;
        ScalarUwbSample sample;
    };
    Slot slots_[kMaxSlots]{};
};

} // namespace v2v
