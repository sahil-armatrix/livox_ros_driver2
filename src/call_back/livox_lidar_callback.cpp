//
// The MIT License (MIT)
//
// Copyright (c) 2022 Livox. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//

#include "livox_lidar_callback.h"

#include <string>
#include <thread>
#include <iostream>
#include <fstream>
#include <chrono>
#include <cstring>
#include <iomanip>

namespace livox_ros {

void LivoxLidarCallback::LidarInfoChangeCallback(const uint32_t handle,
                                           const LivoxLidarInfo* info,
                                           void* client_data) {
  if (client_data == nullptr) {
    std::cout << "lidar info change callback failed, client data is nullptr" << std::endl;
    return;
  }
  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);

  LidarDevice* lidar_device = GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "found lidar not defined in the user-defined config, ip: " << IpNumToString(handle) << std::endl;
    // add lidar device
    uint8_t index = 0;
    int8_t ret = lds_lidar->cache_index_.GetFreeIndex(kLivoxLidarType, handle, index);
    if (ret != 0) {
      std::cout << "failed to add lidar device, lidar ip: " << IpNumToString(handle) << std::endl;
      return;
    }
    LidarDevice *p_lidar = &(lds_lidar->lidars_[index]);
    p_lidar->lidar_type = kLivoxLidarType;
  } else {
    // set the lidar according to the user-defined config
    const UserLivoxLidarConfig& config = lidar_device->livox_config;

    // lock for modify the lidar device set_bits
    {
      std::lock_guard<std::mutex> lock(lds_lidar->config_mutex_);
      if (config.pcl_data_type != -1 ) {
        lidar_device->livox_config.set_bits |= kConfigDataType;
        SetLivoxLidarPclDataType(handle, static_cast<LivoxLidarPointDataType>(config.pcl_data_type),
                                LivoxLidarCallback::SetDataTypeCallback, lds_lidar);
        std::cout << "set pcl data type, handle: " << handle << ", data type: "
                  << static_cast<int32_t>(config.pcl_data_type) << std::endl;
      }
      if (config.pattern_mode != -1) {
        lidar_device->livox_config.set_bits |= kConfigScanPattern;
        SetLivoxLidarScanPattern(handle, static_cast<LivoxLidarScanPattern>(config.pattern_mode),
                              LivoxLidarCallback::SetPatternModeCallback, lds_lidar);
        std::cout << "set scan pattern, handle: " << handle << ", scan pattern: "
                  << static_cast<int32_t>(config.pattern_mode) << std::endl;
      }
      if (config.blind_spot_set != -1) {
        lidar_device->livox_config.set_bits |= kConfigBlindSpot;
        SetLivoxLidarBlindSpot(handle, config.blind_spot_set,
                              LivoxLidarCallback::SetBlindSpotCallback, lds_lidar);

        std::cout << "set blind spot, handle: " << handle << ", blind spot distance: "
                  << config.blind_spot_set << std::endl;
      }
      if (config.dual_emit_en != -1) {
        lidar_device->livox_config.set_bits |= kConfigDualEmit;
        SetLivoxLidarDualEmit(handle, (config.dual_emit_en == 0 ? false : true),
                              LivoxLidarCallback::SetDualEmitCallback, lds_lidar);
        std::cout << "set dual emit mode, handle: " << handle << ", enable dual emit: "
                  << static_cast<int32_t>(config.dual_emit_en) << std::endl;
      }
    } // free lock for set_bits

    // set extrinsic params into lidar
    LivoxLidarInstallAttitude attitude {
      config.extrinsic_param.roll,
      config.extrinsic_param.pitch,
      config.extrinsic_param.yaw,
      config.extrinsic_param.x,
      config.extrinsic_param.y,
      config.extrinsic_param.z
    };
    SetLivoxLidarInstallAttitude(config.handle, &attitude,
                                 LivoxLidarCallback::SetAttitudeCallback, lds_lidar);
  }

  std::cout << "begin to change work mode to 'Normal', handle: " << handle << std::endl;
  SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, WorkModeChangedCallback, nullptr);
  EnableLivoxLidarImuData(handle, LivoxLidarCallback::EnableLivoxLidarImuDataCallback, lds_lidar);
  return;
}

void LivoxLidarCallback::WorkModeChangedCallback(livox_status status,
                                                 uint32_t handle,
                                                 LivoxLidarAsyncControlResponse *response,
                                                 void *client_data) {
  if (status != kLivoxLidarStatusSuccess) {
    std::cout << "failed to change work mode, handle: " << handle << ", try again..."<< std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(1));
    SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, WorkModeChangedCallback, nullptr);
    return;
  }
  std::cout << "successfully change work mode, handle: " << handle << std::endl;
  return;
}

void LivoxLidarCallback::SetDataTypeCallback(livox_status status, uint32_t handle,
                                             LivoxLidarAsyncControlResponse *response,
                                             void *client_data) {
  LidarDevice* lidar_device =  GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "failed to set data type since no lidar device found, handle: "
              << handle << std::endl;
    return;
  }
  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);

  if (status == kLivoxLidarStatusSuccess) {
    std::lock_guard<std::mutex> lock(lds_lidar->config_mutex_);
    lidar_device->livox_config.set_bits &= ~((uint32_t)(kConfigDataType));
    if (!lidar_device->livox_config.set_bits) {
      lidar_device->connect_state = kConnectStateSampling;
    }
    std::cout << "successfully set data type, handle: " << handle
              << ", set_bit: " << lidar_device->livox_config.set_bits << std::endl;
  } else if (status == kLivoxLidarStatusTimeout) {
    const UserLivoxLidarConfig& config = lidar_device->livox_config;
    SetLivoxLidarPclDataType(handle, static_cast<LivoxLidarPointDataType>(config.pcl_data_type),
                             LivoxLidarCallback::SetDataTypeCallback, client_data);
    std::cout << "set data type timeout, handle: " << handle
              << ", try again..." << std::endl;
  } else {
    std::cout << "failed to set data type, handle: " << handle
              << ", return code: " << response->ret_code
              << ", error key: " << response->error_key << std::endl;
  }
  return;
}

void LivoxLidarCallback::SetPatternModeCallback(livox_status status, uint32_t handle,
                                                LivoxLidarAsyncControlResponse *response,
                                                void *client_data) {
  LidarDevice* lidar_device =  GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "failed to set pattern mode since no lidar device found, handle: "
              << handle << std::endl;
    return;
  }
  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);

  if (status == kLivoxLidarStatusSuccess) {
    std::lock_guard<std::mutex> lock(lds_lidar->config_mutex_);
    lidar_device->livox_config.set_bits &= ~((uint32_t)(kConfigScanPattern));
    if (!lidar_device->livox_config.set_bits) {
      lidar_device->connect_state = kConnectStateSampling;
    }
    std::cout << "successfully set pattern mode, handle: " << handle
              << ", set_bit: " << lidar_device->livox_config.set_bits << std::endl;
  } else if (status == kLivoxLidarStatusTimeout) {
    const UserLivoxLidarConfig& config = lidar_device->livox_config;
    SetLivoxLidarScanPattern(handle, static_cast<LivoxLidarScanPattern>(config.pattern_mode),
                             LivoxLidarCallback::SetPatternModeCallback, client_data);
    std::cout << "set pattern mode timeout, handle: " << handle
              << ", try again..." << std::endl;
  } else {
    std::cout << "failed to set pattern mode, handle: " << handle
              << ", return code: " << response->ret_code
              << ", error key: " << response->error_key << std::endl;
  }
  return;
}

void LivoxLidarCallback::SetBlindSpotCallback(livox_status status, uint32_t handle,
                                              LivoxLidarAsyncControlResponse *response,
                                              void *client_data) {
  LidarDevice* lidar_device =  GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "failed to set blind spot since no lidar device found, handle: "
              << handle << std::endl;
    return;
  }
  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);

  if (status == kLivoxLidarStatusSuccess) {
    std::lock_guard<std::mutex> lock(lds_lidar->config_mutex_);
    lidar_device->livox_config.set_bits &= ~((uint32_t)(kConfigBlindSpot));
    if (!lidar_device->livox_config.set_bits) {
      lidar_device->connect_state = kConnectStateSampling;
    }
    std::cout << "successfully set blind spot, handle: " << handle
              << ", set_bit: " << lidar_device->livox_config.set_bits << std::endl;
  } else if (status == kLivoxLidarStatusTimeout) {
    const UserLivoxLidarConfig& config = lidar_device->livox_config;
    SetLivoxLidarBlindSpot(handle, config.blind_spot_set,
                           LivoxLidarCallback::SetBlindSpotCallback, client_data);
    std::cout << "set blind spot timeout, handle: " << handle
              << ", try again..." << std::endl;
  } else {
    std::cout << "failed to set blind spot, handle: " << handle
              << ", return code: " << response->ret_code
              << ", error key: " << response->error_key << std::endl;
  }
  return;
}

void LivoxLidarCallback::SetDualEmitCallback(livox_status status, uint32_t handle,
                                             LivoxLidarAsyncControlResponse *response,
                                             void *client_data) {
  LidarDevice* lidar_device =  GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "failed to set dual emit mode since no lidar device found, handle: "
              << handle << std::endl;
    return;
  }

  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);
  if (status == kLivoxLidarStatusSuccess) {
    std::lock_guard<std::mutex> lock(lds_lidar->config_mutex_);
    lidar_device->livox_config.set_bits &= ~((uint32_t)(kConfigDualEmit));
    if (!lidar_device->livox_config.set_bits) {
      lidar_device->connect_state = kConnectStateSampling;
    }
    std::cout << "successfully set dual emit mode, handle: " << handle
              << ", set_bit: " << lidar_device->livox_config.set_bits << std::endl;
  } else if (status == kLivoxLidarStatusTimeout) {
    const UserLivoxLidarConfig& config = lidar_device->livox_config;
    SetLivoxLidarDualEmit(handle, config.dual_emit_en,
                          LivoxLidarCallback::SetDualEmitCallback, client_data);
    std::cout << "set dual emit mode timeout, handle: " << handle
              << ", try again..." << std::endl;
  } else {
    std::cout << "failed to set dual emit mode, handle: " << handle
              << ", return code: " << response->ret_code
              << ", error key: " << response->error_key << std::endl;
  }
  return;
}

void LivoxLidarCallback::SetAttitudeCallback(livox_status status, uint32_t handle,
                                             LivoxLidarAsyncControlResponse *response,
                                             void *client_data) {
  LidarDevice* lidar_device =  GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "failed to set dual emit mode since no lidar device found, handle: "
              << handle << std::endl;
    return;
  }

  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);
  if (status == kLivoxLidarStatusSuccess) {
    std::cout << "successfully set lidar attitude, ip: " << IpNumToString(handle) << std::endl;
  } else if (status == kLivoxLidarStatusTimeout) {
    std::cout << "set lidar attitude timeout, ip: " << IpNumToString(handle)
              << ", try again..." << std::endl;
    const UserLivoxLidarConfig& config = lidar_device->livox_config;
    LivoxLidarInstallAttitude attitude {
      config.extrinsic_param.roll,
      config.extrinsic_param.pitch,
      config.extrinsic_param.yaw,
      config.extrinsic_param.x,
      config.extrinsic_param.y,
      config.extrinsic_param.z
    };
    SetLivoxLidarInstallAttitude(config.handle, &attitude,
                                 LivoxLidarCallback::SetAttitudeCallback, lds_lidar);
  } else {
    std::cout << "failed to set lidar attitude, ip: " << IpNumToString(handle) << std::endl;
  }
}

void LivoxLidarCallback::EnableLivoxLidarImuDataCallback(livox_status status, uint32_t handle,
                                                         LivoxLidarAsyncControlResponse *response,
                                                         void *client_data) {
  LidarDevice* lidar_device =  GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "failed to set pattern mode since no lidar device found, handle: "
              << handle << std::endl;
    return;
  }
  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);

  if (response == nullptr) {
    std::cout << "failed to get response since no lidar IMU sensor found, handle: "
              << handle << std::endl;
    return;
  }

  if (status == kLivoxLidarStatusSuccess) {
    std::cout << "successfully enable Livox Lidar imu, ip: " << IpNumToString(handle) << std::endl;
  } else if (status == kLivoxLidarStatusTimeout) {
    std::cout << "enable Livox Lidar imu timeout, ip: " << IpNumToString(handle)
              << ", try again..." << std::endl;
    EnableLivoxLidarImuData(handle, LivoxLidarCallback::EnableLivoxLidarImuDataCallback, lds_lidar);
  } else {
    std::cout << "failed to enable Livox Lidar imu, ip: " << IpNumToString(handle) << std::endl;
  }
}

void LivoxLidarCallback::QueryInternalInfoCallback(livox_status status, uint32_t handle,
                                                    LivoxLidarDiagInternalInfoResponse* response,
                                                    void *client_data) {
  if (status != kLivoxLidarStatusSuccess || response == nullptr) {
    std::cout << "failed to query internal info, handle: " << handle << std::endl;
    return;
  }

  // Parse key-value pairs from the response data
  uint16_t param_num = response->param_num;
  uint8_t* data = response->data;
  uint16_t offset = 0;

  int32_t core_temp = 0;
  int32_t env_temp = 0;
  bool got_core = false;
  bool got_env = false;

  for (uint16_t i = 0; i < param_num; ++i) {
    uint16_t key = 0;
    std::memcpy(&key, &data[offset], sizeof(uint16_t));
    offset += sizeof(uint16_t);

    uint16_t val_len = 0;
    std::memcpy(&val_len, &data[offset], sizeof(uint16_t));
    offset += sizeof(uint16_t);

    if (key == static_cast<uint16_t>(kKeyCoreTemp)) {
      std::memcpy(&core_temp, &data[offset], sizeof(int32_t));
      got_core = true;
    } else if (key == static_cast<uint16_t>(kKeyEnvironmentTemp)) {
      std::memcpy(&env_temp, &data[offset], sizeof(int32_t));
      got_env = true;
    }

    offset += val_len;
  }

  // Log to CSV file
  auto now = std::chrono::system_clock::now();
  auto time_t_now = std::chrono::system_clock::to_time_t(now);
  auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      now.time_since_epoch()) % 1000;

  char time_buf[64];
  std::strftime(time_buf, sizeof(time_buf), "%Y-%m-%d %H:%M:%S", std::localtime(&time_t_now));

  std::string log_path = "/tmp/livox_temperature_log.csv";
  bool file_exists = std::ifstream(log_path).good();

  std::ofstream log_file(log_path, std::ios::app);
  if (!file_exists) {
    log_file << "timestamp,ip,core_temp_C,environment_temp_C" << std::endl;
  }

  // Temperature is reported in 0.01°C units
  auto fmt_temp = [](int32_t raw) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%.2f", raw / 100.0);
    return std::string(buf);
  };

  log_file << time_buf << "." << std::setfill('0') << std::setw(3) << ms.count()
           << "," << IpNumToString(handle)
           << "," << (got_core ? fmt_temp(core_temp) : "N/A")
           << "," << (got_env ? fmt_temp(env_temp) : "N/A")
           << std::endl;

  std::cout << "[TempLog] " << time_buf << " | ip: " << IpNumToString(handle)
            << " | core: " << (got_core ? fmt_temp(core_temp) : "N/A") << "°C"
            << " | env: " << (got_env ? fmt_temp(env_temp) : "N/A") << "°C"
            << std::endl;
}

LidarDevice* LivoxLidarCallback::GetLidarDevice(const uint32_t handle, void* client_data) {
  if (client_data == nullptr) {
    std::cout << "failed to get lidar device, client data is nullptr" << std::endl;
    return nullptr;
  }

  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);
  uint8_t index = 0;
  int8_t ret = lds_lidar->cache_index_.GetIndex(kLivoxLidarType, handle, index);
  if (ret != 0) {
    return nullptr;
  }

  return &(lds_lidar->lidars_[index]);
}

} // namespace livox_ros
