#include "mpu6050.hpp"

#include <chrono>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>

namespace pi {

namespace {

constexpr std::uint8_t REG_SMPLRT_DIV = 0x19;
constexpr std::uint8_t REG_CONFIG = 0x1A;
constexpr std::uint8_t REG_GYRO_CONFIG = 0x1B;
constexpr std::uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr std::uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr std::uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr std::uint8_t REG_WHO_AM_I = 0x75;

constexpr std::uint8_t WHO_AM_I_VALUE = 0x68;
constexpr std::uint8_t CONFIG_DLPF_3 = 0x03;
constexpr std::uint8_t GYRO_RANGE_250 = 0x00;
constexpr std::uint8_t ACCEL_RANGE_2G = 0x00;
constexpr std::uint8_t SMPLRT_DIV_200HZ = 0x04;

constexpr float ACCEL_LSB_PER_G = 16384.0f;
constexpr float GYRO_LSB_PER_DPS = 131.0f;
constexpr std::chrono::milliseconds CALIBRATION_INTERVAL{5};

}

Mpu6050::Mpu6050(const std::string &device, std::uint8_t address)
    : device_(device), address_(address) {
}

Mpu6050::~Mpu6050() {
    close();
}

bool Mpu6050::open() {
    close();

    fd_ = ::open(device_.c_str(), O_RDWR);
    if (fd_ < 0)
        return false;

    if (::ioctl(fd_, I2C_SLAVE, address_) < 0) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    std::uint8_t who_am_i = 0;
    if (!readReg(REG_WHO_AM_I, who_am_i) || who_am_i != WHO_AM_I_VALUE) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    if (!writeReg(REG_PWR_MGMT_1, 0x00) ||
        !writeReg(REG_CONFIG, CONFIG_DLPF_3) ||
        !writeReg(REG_GYRO_CONFIG, GYRO_RANGE_250) ||
        !writeReg(REG_ACCEL_CONFIG, ACCEL_RANGE_2G) ||
        !writeReg(REG_SMPLRT_DIV, SMPLRT_DIV_200HZ)) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    gz_bias_raw_ = 0;
    return true;
}

void Mpu6050::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool Mpu6050::calibrateGyroZBias(std::size_t samples) {
    if (fd_ < 0 || samples == 0)
        return false;

    long long sum = 0;
    std::size_t good_samples = 0;
    RawData raw;

    for (std::size_t i = 0; i < samples; i++) {
        if (readRaw(raw)) {
            sum += raw.gz;
            good_samples++;
        }
        std::this_thread::sleep_for(CALIBRATION_INTERVAL);
    }

    if (good_samples < samples / 2)
        return false;

    gz_bias_raw_ = static_cast<std::int16_t>(sum / static_cast<long long>(good_samples));
    return true;
}

bool Mpu6050::read(slam::ImuSample &sample, long long timestamp_ms) {
    RawData raw;
    if (!readRaw(raw))
        return false;

    sample.timestamp_ms = timestamp_ms;
    sample.ax_g = static_cast<float>(raw.ax) / ACCEL_LSB_PER_G;
    sample.ay_g = static_cast<float>(raw.ay) / ACCEL_LSB_PER_G;
    sample.az_g = static_cast<float>(raw.az) / ACCEL_LSB_PER_G;
    sample.gx_dps = static_cast<float>(raw.gx) / GYRO_LSB_PER_DPS;
    sample.gy_dps = static_cast<float>(raw.gy) / GYRO_LSB_PER_DPS;
    sample.gz_dps = static_cast<float>(raw.gz - gz_bias_raw_) / GYRO_LSB_PER_DPS;
    sample.temp_c = static_cast<float>(raw.temp) / 340.0f + 36.53f;
    return true;
}

bool Mpu6050::writeReg(std::uint8_t reg, std::uint8_t value) {
    if (fd_ < 0)
        return false;

    std::uint8_t buffer[2] = {reg, value};
    return ::write(fd_, buffer, sizeof(buffer)) == static_cast<ssize_t>(sizeof(buffer));
}

bool Mpu6050::readReg(std::uint8_t reg, std::uint8_t &value) {
    return readRegs(reg, &value, 1);
}

bool Mpu6050::readRegs(std::uint8_t reg, std::uint8_t *data, std::size_t len) {
    if (fd_ < 0 || len == 0)
        return false;

    if (::write(fd_, &reg, 1) != 1)
        return false;

    return ::read(fd_, data, len) == static_cast<ssize_t>(len);
}

bool Mpu6050::readRaw(RawData &data) {
    std::uint8_t buffer[14];
    if (!readRegs(REG_ACCEL_XOUT_H, buffer, sizeof(buffer)))
        return false;

    data.ax = combineBytes(buffer + 0);
    data.ay = combineBytes(buffer + 2);
    data.az = combineBytes(buffer + 4);
    data.temp = combineBytes(buffer + 6);
    data.gx = combineBytes(buffer + 8);
    data.gy = combineBytes(buffer + 10);
    data.gz = combineBytes(buffer + 12);
    return true;
}

std::int16_t Mpu6050::combineBytes(const std::uint8_t *data) {
    const std::uint16_t raw =
        static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[0]) << 8) |
        static_cast<std::uint16_t>(data[1]);
    return static_cast<std::int16_t>(raw);
}

}
