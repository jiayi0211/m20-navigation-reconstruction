#ifndef ELEVATION_MAP__ELEVATION_MAP_HPP_
#define ELEVATION_MAP__ELEVATION_MAP_HPP_

#include "log4cplus_dr/dr_logger.hpp"
#include "traversability_estimation/types.hpp"
#include <grid_map_core/GridMap.hpp>
// #include <grid_map_ros/GridMapRosConverter.hpp>
#include "traversability_estimation/types.hpp"
#include <pcl/point_cloud.h>
// #include <pcl/point_types.h>
// #include <rclcpp/rclcpp.hpp>

namespace elevation_map {
class ElevationMap {
public:
  ElevationMap();

  // 设置地图几何（尺寸、分辨率、初始位置）
  void setGeometry(double length_x, double length_y, double resolution, double center_x, double center_y);

  // 添加点云（点云需已转换到地图坐标系）
  // @param point_cloud: 地图坐标系下的点云
  // @param measurement_variance: 固定的测量方差（m^2）
  // @param timestamp: 点云时间戳（用于判断同一扫描周期）
  bool add(const PointCloudConstPtr& point_cloud, double measurement_variance, double current_time);
  // 移动地图中心（使机器人位于新位置）
  void move(const Eigen::Vector2d& new_center);

  // 获取原始地图（用于发布）
  const grid_map::GridMap& getRawMap() const {
    return raw_map_;
  }

  // 获取地图帧ID
  const std::string& getFrameId() const {
    return raw_map_.getFrameId();
  }

  // 设置地图帧ID
  void setFrameId(const std::string& frame_id) {
    raw_map_.setFrameId(frame_id);
  }

  int fixInvalidElevationNearRobot(const TraOdometry& odom_msg, double search_range, int fix_radius);

private:
  grid_map::GridMap raw_map_;

  // 参数（可后续从配置文件加载）
  double min_variance_ = 0.0025;       // 最小方差
  double max_variance_ = 0.01;         // 最大方差 默认0.01
  double mahalanobis_threshold_ = 2.0; // 马氏距离阈值 默认3.0
  double multi_height_noise_ = 0.005;  // 多层结构时的方差增量
  double scanning_duration_ = 0.3;     // 同一扫描周期时长（秒）
  double increase_height_alpha_ = 0.0; // 新高点完全覆盖旧高度的速度

  // 辅助函数：限制方差范围
  void clampVariance();
  double loop_time_ = -1.0;
};

} // namespace elevation_map

#endif // ELEVATION_MAP__ELEVATION_MAP_HPP_
