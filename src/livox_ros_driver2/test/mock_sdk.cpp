// Link only into the offline test executable. No SDK network I/O.
#include "lds_lidar.h"
#include <livox_lidar_api.h>
#include <chrono>
#include <thread>
#include <cstring>
#include <atomic>
#include <cstdlib>

namespace {
std::atomic<bool> stop{false};
std::thread sender;
uint32_t handle = 0;
}

extern "C" {
bool __wrap_LivoxLidarSdkInit(const char*, const char*, const LivoxLidarLoggerCfgInfo*) {
  return true;
}
void __wrap_LivoxLidarSdkUninit() {}

void __wrap_SetLivoxLidarInfoChangeCallback(LivoxLidarInfoChangeCallback, void* client) {
  auto& lidar = static_cast<livox_ros::LdsLidar*>(client)->lidars_[0];
  handle = lidar.handle;
  lidar.connect_state = livox_ros::kConnectStateSampling;
}

uint16_t __wrap_LivoxLidarAddPointCloudObserver(LivoxLidarPointCloudObserver cb, void* client) {
  if (std::getenv("TEST_LIVOX_STREAM")) {
    sender = std::thread([=] {
      const size_t header = offsetof(LivoxLidarEthernetPacket, data);
      LivoxLidarCartesianHighRawPoint points[2] = {{1000, 0, 0, 1, 0}, {2000, 0, 0, 2, 0}};
      LivoxLidarImuRawPoint imu = {0, 0, 0, 0, 0, 1};
      uint8_t bytes[header + sizeof(points)]{};
      auto* packet = reinterpret_cast<LivoxLidarEthernetPacket*>(bytes);
      while (!stop) {
        packet->data_type = kLivoxLidarCartesianCoordinateHighData;
        packet->length = sizeof(bytes);
        packet->time_interval = 1000;
        packet->dot_num = 65535;  // Inconsistent with payload size, must be dropped.
        cb(handle, kLivoxLidarTypeMid360s, packet, client);
        packet->dot_num = 2;
        std::memcpy(packet->data, points, sizeof(points));
        cb(handle, kLivoxLidarTypeMid360s, packet, client);
        packet->data_type = kLivoxLidarImuData;
        packet->length = header + sizeof(imu);
        packet->dot_num = 1;
        std::memcpy(packet->data, &imu, sizeof(imu));
        cb(handle, kLivoxLidarTypeMid360s, packet, client);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    });
  }
  return 1;
}

void __wrap_LivoxLidarRemovePointCloudObserver(uint16_t) {
  stop = true;
  if (sender.joinable()) sender.join();
}
}
