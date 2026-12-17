#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "../common/types.hpp"

namespace pi {

class Mpu6050 {
public:
    explicit Mpu6050(const std::string &device = "/dev/i2c-1", std::uint8_t address = 0x68);
    ~Mpu6050();

    bool open();
    void close();
    bool calibrateGyroZBias(std::size_t samples = 200);
    bool read(slam::ImuSample &sample, long long timestamp_ms);

private:
    struct RawData {
        std::int16_t ax;
        std::int16_t ay;
        std::int16_t az;
        std::int16_t temp;
        std::int16_t gx;
        std::int16_t gy;
        std::int16_t gz;
    };

    bool writeReg(std::uint8_t reg, std::uint8_t value);
    bool readReg(std::uint8_t reg, std::uint8_t &value);
    bool readRegs(std::uint8_t reg, std::uint8_t *data, std::size_t len);
    bool readRaw(RawData &data);
    static std::int16_t combineBytes(const std::uint8_t *data);

    int fd_ = -1;
    std::string device_;
    std::uint8_t address_ = 0x68;
    std::int16_t gz_bias_raw_ = 0;
};

}
