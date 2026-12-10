#include <iostream>
#include <fstream>
#include <filesystem>
#include <csignal>
#include <chrono>
#include <cmath>
#include <vector>
#include <string>
#include "sl_lidar.h"
#include "sl_lidar_driver.h"

using namespace sl;
namespace fs = std::filesystem;

volatile bool keep_running = true;

void sigint_handler(int)
{
    keep_running = false;
}

std::string findPort(ILidarDriver *drv, sl_u32 baudrate = 115200)
{
    std::vector<std::string> candidates;

    for (const auto &entry : fs::directory_iterator("/dev"))
    {
        std::string path = entry.path().string();
        if (path.find("ttyUSB") != std::string::npos ||
            path.find("cu.usbserial") != std::string::npos ||
            path.find("cu.SLAB_USBtoUART") != std::string::npos)
        {
            candidates.push_back(path);
        }
    }

    for (const auto &port : candidates)
    {
        auto channel = createSerialPortChannel(port.c_str(), baudrate);
        if (!channel)
            continue;

        if (SL_IS_OK(drv->connect(*channel)))
        {
            sl_lidar_response_device_info_t devInfo;
            if (SL_IS_OK(drv->getDeviceInfo(devInfo)))
            {
                drv->disconnect();
                delete *channel;
                return port;
            }
            drv->disconnect();
        }
        delete *channel;
    }

    return "";
}

int main()
{
    sl_u32 baudrate = 115200;
    std::ofstream out("data/output.csv");
    if (!out.is_open())
    {
        std::cerr << "Failed to open file for writing.\n";
        return 1;
    }

    out << "scan_id,timestamp_ms,angle_rad,dist_m\n";
    signal(SIGINT, sigint_handler);

    ILidarDriver *drv = *createLidarDriver();
    if (!drv)
    {
        std::cerr << "Failed to allocate LiDAR driver\n";
        out.close();
        return -1;
    }

    std::string port = findPort(drv, 115200);
    if (port.empty())
    {
        std::cerr << "Could not detect RPLIDAR on any port.\n";
        delete drv;
        out.close();
        return -1;
    }

    IChannel *channel = *createSerialPortChannel(port.c_str(), baudrate);
    if (!channel || SL_IS_FAIL(drv->connect(channel)))
    {
        std::cerr << "Failed to connect to RPLIDAR on " << port << "\n";
        delete drv;
        out.close();
        return -1;
    }

    drv->setMotorSpeed();
    if (SL_IS_FAIL(drv->startScan(0, 1)))
    {
        std::cerr << "Failed to start scan\n";
        drv->setMotorSpeed(0);
        delete drv;
        delete channel;
        out.close();
        return -1;
    }

    std::cout << "Scanning... (Ctrl + c to stop)\n";
    size_t scan_id = 0;
    auto start_time = std::chrono::steady_clock::now();

    while (keep_running)
    {
        sl_lidar_response_measurement_node_hq_t nodes[8192];
        size_t count = sizeof(nodes) / sizeof(nodes[0]);

        sl_result output = drv->grabScanDataHq(nodes, count);

        if (SL_IS_OK(output))
        {
            drv->ascendScanData(nodes, count);

            auto now = std::chrono::steady_clock::now();

            long long timestamp_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time).count();

            for (size_t i = 0; i < count; i++)
            {
                float angle_deg = nodes[i].angle_z_q14 * 90.0f / 16384.0f;
                float dist_mm = nodes[i].dist_mm_q2 / 4.0f;
                int quality = nodes[i].quality >> SL_LIDAR_RESP_MEASUREMENT_QUALITY_SHIFT;

                if (dist_mm > 0.0f && quality > 0)
                {
                    float angle_rad = angle_deg * static_cast<float>(M_PI) / 180.0f;
                    float dist_m = dist_mm / 1000.0f;

                    out << scan_id << "," << timestamp_ms << "," << angle_rad << "," << dist_m << "\n";
                }
            }
            scan_id++;
        }
    }

    drv->stop();
    drv->setMotorSpeed(0);
    delete drv;
    delete channel;
    out.close();

    std::cout << "Program stopped\n";
    return 0;
}