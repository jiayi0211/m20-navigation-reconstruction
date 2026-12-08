#ifndef ACCUMULATE_CLOUD_CORE_CONFIG_HPP
#define ACCUMULATE_CLOUD_CORE_CONFIG_HPP

#include <string>
#include <vector>

namespace accumulate_cloud::core {

struct ConfigValidationResult {
  bool ok = false;
  std::string error;
  std::vector<std::string> warnings;
};

struct LidarConfig {
  std::string id;
  std::string side;
  std::vector<double> t_body_lidar_mm;
  std::vector<double> r_body_lidar;
};

struct ObstacleVisibilityMaskConfig {
  std::string mask_yaml_file =
      "resources/visibility_masks/ca9_airy/visibility_mask.yaml";
  double blocked_history_ttl_sec = 2.0;
  std::vector<LidarConfig> lidars;
};

struct AccumulateCloudConfig {
  bool enabled = true;
  std::string obstacle_cloud_topic = "/terrain_obstacle_points";
  std::string odom_topic;
  std::string switch_flag_topic = "/PASSABLE_AREA_ENABLE";
  std::string obstacle_cloud_pub_topic = "/accumulate_cloud/obstacle_points";
  std::string status_code_pub_topic = "/accumulate_cloud/status_code";

  bool wait_for_switch_flag = true;
  bool publish_gravity_tf = true;

  std::string base_link_frame = "base_link";
  std::string base_gravity_frame;

  float in_max_x = 0.0f;
  float in_min_x = 0.0f;
  float in_max_y = 0.0f;
  float in_min_y = 0.0f;
  float in_max_z = 0.0f;
  float in_min_z = 0.0f;

  float out_max_x = 0.0f;
  float out_min_x = 0.0f;
  float out_max_y = 0.0f;
  float out_min_y = 0.0f;
  float out_max_z = 0.0f;
  float out_min_z = 0.0f;

  float leaf_size_xy = 0.0f;
  float leaf_size_z = 0.0f;
  bool enable_obstacle_remove = false;
  float obstacle_remove_box_min_x = -0.4f;
  float obstacle_remove_box_max_x = 0.4f;
  float obstacle_remove_box_min_y = -0.2f;
  float obstacle_remove_box_max_y = 0.2f;

  double sync_watchdog_timeout_sec = 1.0;
  float odom_jump_dis_thres = 0.3f;
  float odom_jump_rot_thres = 0.3f;
  float odom_jump_z_thres = 0.2f;
  double startup_input_grace_period_sec = 2.0;
  double input_watchdog_timeout_sec = 0.5;
  int status_output_stall_frames = 5;

  bool enable_timing_debug_logs = false;
  ObstacleVisibilityMaskConfig obstacle_visibility_mask;

  ConfigValidationResult validateAndFinalize();
};

} // namespace accumulate_cloud::core

#endif // ACCUMULATE_CLOUD_CORE_CONFIG_HPP
