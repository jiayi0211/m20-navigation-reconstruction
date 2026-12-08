#ifndef SIMPLE_ROBOT_MODEL_LOADER_HPP
#define SIMPLE_ROBOT_MODEL_LOADER_HPP

#include "toml.hpp"
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>

namespace simple_robot_model {
  inline constexpr const char* kDefaultHardwareTomlPath = "/var/opt/robot/conf/robot_hardware_info.toml";

  /// model 读取结果
  struct ModelLoadResult {
    std::string model;     ///< 读取到的 model 值（空表示失败）
    bool success{false};   ///< 是否成功
    std::string error_msg; ///< 失败时的原因描述
  };

  /**
   * @brief 判断 TOML 文件是否存在
   */
  inline bool hardwareTomlExists(const std::string& path) {
    std::ifstream ifs(path);
    return ifs.good();
  }

  /**
   * @brief 从 TOML 文件中读取 model 字段
   *
   * 查找优先级：
   *   1. [hardware].model
   *   2. 顶层 model（兜底）
   *
   * @param toml_path TOML 文件路径，默认 kDefaultHardwareTomlPath
   * @return ModelLoadResult
   */
  inline ModelLoadResult loadRobotModel(const std::string& toml_path = kDefaultHardwareTomlPath) {
    ModelLoadResult result;

    // 1. 文件是否存在
    if (!hardwareTomlExists(toml_path)) {
      result.error_msg = "file not found: " + toml_path;
      return result;
    }

    // 2. 解析 TOML
    try {
      const auto config = toml::parse(toml_path);

      // 2a. 优先取 [hardware].model
      if (config.contains("hardware")) {
        const auto& hw = config.at("hardware");
        if (hw.contains("model")) {
          result.model = toml::find<std::string>(hw, "model");
          if (!result.model.empty()) {
            result.success = true;
            return result;
          }
        }
      }

      // 2b. 兜底：顶层 model
      if (config.contains("model")) {
        result.model = toml::find<std::string>(config, "model");
        if (!result.model.empty()) {
          result.success = true;
          return result;
        }
      }

      result.error_msg = "neither [hardware].model nor top-level model found in " + toml_path;
    } catch (const std::exception& e) {
      result.error_msg = std::string("parse error: ") + e.what();
    } catch (...) {
      result.error_msg = "unknown parse error";
    }

    return result;
  }

} // namespace simple_robot_model

#endif // SIMPLE_ROBOT_MODEL_LOADER_HPP
