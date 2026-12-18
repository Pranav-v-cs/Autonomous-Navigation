#pragma once

#include <cstdint>

namespace slam {

constexpr std::uint16_t UDP_MAGIC = 0x534C; // "SL"
constexpr std::uint8_t UDP_VERSION = 1;
constexpr std::uint8_t UDP_SENSOR_LIDAR = 1;
constexpr std::uint8_t UDP_SENSOR_IMU = 2;
constexpr std::uint16_t UDP_DEFAULT_PORT = 5005;

#pragma pack(push, 1)
struct UdpPacket {
    std::uint16_t magic = UDP_MAGIC;
    std::uint8_t version = UDP_VERSION;
    std::uint8_t sensor_type = 0;
    std::uint32_t seq = 0;
    std::uint64_t timestamp_ms = 0;
    std::uint32_t scan_id = 0;
    float angle_rad = 0.0f;
    float dist_m = 0.0f;
    std::uint16_t quality = 0;
    std::uint16_t reserved = 0;
    float ax_g = 0.0f;
    float ay_g = 0.0f;
    float az_g = 0.0f;
    float gx_dps = 0.0f;
    float gy_dps = 0.0f;
    float gz_dps = 0.0f;
    float temp_c = 0.0f;
};
#pragma pack(pop)

static_assert(sizeof(UdpPacket) == 60, "UdpPacket must be packed");

inline UdpPacket makeLidarPacket(std::uint32_t seq, std::uint64_t timestamp_ms, std::uint32_t scan_id,
                                 float angle_rad, float dist_m, std::uint16_t quality) {
    UdpPacket p;
    p.sensor_type = UDP_SENSOR_LIDAR;
    p.seq = seq;
    p.timestamp_ms = timestamp_ms;
    p.scan_id = scan_id;
    p.angle_rad = angle_rad;
    p.dist_m = dist_m;
    p.quality = quality;
    return p;
}

inline UdpPacket makeImuPacket(std::uint32_t seq, std::uint64_t timestamp_ms,
                               float ax_g, float ay_g, float az_g,
                               float gx_dps, float gy_dps, float gz_dps, float temp_c) {
    UdpPacket p;
    p.sensor_type = UDP_SENSOR_IMU;
    p.seq = seq;
    p.timestamp_ms = timestamp_ms;
    p.ax_g = ax_g;
    p.ay_g = ay_g;
    p.az_g = az_g;
    p.gx_dps = gx_dps;
    p.gy_dps = gy_dps;
    p.gz_dps = gz_dps;
    p.temp_c = temp_c;
    return p;
}

inline bool validPacket(const UdpPacket &p) {
    return p.magic == UDP_MAGIC && p.version == UDP_VERSION &&
           (p.sensor_type == UDP_SENSOR_LIDAR || p.sensor_type == UDP_SENSOR_IMU);
}

} // namespace slam
