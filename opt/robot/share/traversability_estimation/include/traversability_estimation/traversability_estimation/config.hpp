#ifndef ELEVATION_MAP_CONFIG_HPP
#define ELEVATION_MAP_CONFIG_HPP

#include <Eigen/Dense>

#include <string>
#include <vector>

namespace elevation_map {

  struct ElevationMapConfig {
    // 地图参数
    double map_length_x = 8.0;
    double map_length_y = 8.0;
    double map_resolution = 0.1;
    double measurement_variance = 0.01;
    double voxel_leaf_size = 0.05;
    double move_threshold = 1.0; // 地图更新阈值

    // 话题名称
    std::string input_cloud_topic = "/LOC_BODY_POINTS";
    std::string output_cloud_topic = "/terrain_obstacle_points";
    std::string switch_flag_topic = "/PASSABLE_AREA_ENABLE";
    std::string status_code_pub_topic = "/traversability_status_code";
    std::string odom_topic = "/ODOM";

    // 坐标系
    std::string map_frame_id = "map";
    std::string base_link_frame_id = "base_link";
    std::string base_gravity_frame_id = "base_gravity";

    // 同步参数
    int sync_queue_size = 10;

    // 机器人几何参数
    double robot_length = 0.9;          // 机器人长度（x方向）
    double robot_width = 0.6;           // 机器人宽度（y方向）
    double robot_baselink_height = 0.5; // 机器人base_link高度

    // 障碍物检测参数
    double obstacle_z_threshold = 0.2;                // 障碍物高度阈值
    double obstacle_map_z_threshold = 0.4;            // 地图障碍物高度阈值
    double obstacle_map_z_slope_mode_threshold = 1.0; // 地图障碍物高度阈值
    double step_critical = 0.3;                       // 临界台阶高度

    // 滤波参数
    bool use_relative_odom = true;
    bool wait_for_switch_flag = true;
    bool pub_rawmap = false;
    double filter_ground_height = 0.2;
    double robot_cloudpoint_filter_buffer_f = 0.0;
    double robot_cloudpoint_filter_buffer_r = 0.1;
    double robot_cloudpoint_filter_buffer_w = 0.01;
    double robot_cloudpoint_filter_lidar = 0.1;
    double robot_cloudpoint_filter_buffer_z = 0.4;
    double robot_cloudpoint_filter_slope = 0.4;
    double slope_angle_threshold = 0.2;

    double slope_check_distance = 1.5;
    bool use_motion_height = true;
    double outlier_filter_radius = 0.1;   // 搜索半径 (邻居距离)
    int outlier_filter_min_neighbors = 3; // 最小邻居数 (邻居数量)
    // 修复参数
    int fix_radius = 3;
    std::string robot_type = "None";

    // 代价地图参数
    bool costmap_switch = false;
    double costmap_height_weight = 0.5;                     // 高度差代价权重
    double costmap_roughness_weight = 0.5;                  // 粗糙度代价权重
    int costmap_roughness_window = 3;                       // 粗糙度计算窗口大小
    double costmap_max_cost = 0.5;                          // 总代价缩放系数
    double costmap_cutoff_cost = 0.3;                       // 总代价截断偏移
    std::string costmap_topic = "/traversability_cost_map"; // 代价地图发布话题
  };

} // namespace elevation_map

#endif // ELEVATION_MAP_CONFIG_HPP
