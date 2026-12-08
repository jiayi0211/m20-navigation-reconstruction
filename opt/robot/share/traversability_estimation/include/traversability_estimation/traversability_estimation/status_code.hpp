#ifndef ELEVATION_MAP_UTILS_STATUS_CODE_HPP
#define ELEVATION_MAP_UTILS_STATUS_CODE_HPP

#include <cstdint>

namespace elevation_map::utils {

  //
  enum class StatusCode : int32_t {
    OK_RUNNING = 100, // 正常处理中
    OK_IDLE_WAIT_SWITCH = 101,
    ERR_CLOUD_TIMEOUT = 1000, // cloud 输入超过 2s 未更新
    ERR_ODOM_TIMEOUT = 1001,  // odom 输入超过 2s 未更新
    ERR_SYNC_STALL = 1002,    // cloud/odom 有输入但同步回调超过 2s 未触发
    ERR_IMU_TIMEOUT_REQUIRED = 1003,
    ERR_OUTPUT_STALL = 1004, // 连续 5 帧未成功发布核心输出
    FATAL_CONFIG_INVALID = 1900,
    FATAL_INIT_FAILED = 1901,
    FATAL_RUNTIME_EXCEPTION = 1902, // 运行期不可恢复异常
  };

  inline constexpr int32_t toInt(StatusCode code) {
    return static_cast<int32_t>(code);
  }

  inline const char* toString(StatusCode code) {
    switch (code) {
    case StatusCode::OK_RUNNING:
      return "OK_RUNNING";
    case StatusCode::OK_IDLE_WAIT_SWITCH:
      return "OK_IDLE_WAIT_SWITCH";
    case StatusCode::ERR_CLOUD_TIMEOUT:
      return "ERR_CLOUD_TIMEOUT";
    case StatusCode::ERR_ODOM_TIMEOUT:
      return "ERR_ODOM_TIMEOUT";
    case StatusCode::ERR_SYNC_STALL:
      return "ERR_SYNC_STALL";
    case StatusCode::ERR_IMU_TIMEOUT_REQUIRED:
      return "ERR_IMU_TIMEOUT_REQUIRED";
    case StatusCode::ERR_OUTPUT_STALL:
      return "ERR_OUTPUT_STALL";
    case StatusCode::FATAL_CONFIG_INVALID:
      return "FATAL_CONFIG_INVALID";
    case StatusCode::FATAL_INIT_FAILED:
      return "FATAL_INIT_FAILED";
    case StatusCode::FATAL_RUNTIME_EXCEPTION:
      return "FATAL_RUNTIME_EXCEPTION";
    default:
      return "UNKNOWN_STATUS";
    }
  }

} // namespace elevation_map::utils

#endif // ELEVATION_MAP_UTILS_STATUS_CODE_HPP
