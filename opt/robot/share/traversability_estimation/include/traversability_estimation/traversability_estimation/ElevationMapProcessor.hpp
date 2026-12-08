#ifndef ELEVATION_MAP_PROCESSOR_HPP
#define ELEVATION_MAP_PROCESSOR_HPP
#include "log4cplus_dr/dr_logger.hpp"
#include "traversability_estimation/ElevationMap.hpp"
#include "traversability_estimation/TraversabilityEstimator.hpp"
#include "traversability_estimation/config.hpp"
#include "traversability_estimation/status_code.hpp"
#include "traversability_estimation/telemetry_collector.hpp"
#include "traversability_estimation/types.hpp"
#include <pcl/common/transforms.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/radius_outlier_removal.h>

#include <functional>
#include <iomanip>
#include <memory>
#include <mutex>

namespace elevation_map {

  // 定义结果回调函数类型
  using MapResultCallback = std::function<void(const grid_map::GridMap&)>;
  using ObstacleResultCallback = std::function<void(const PointCloudPtr&)>;
  using ObstacleCloudBaseGravityCallback =
      std::function<void(const PointCloudPtr&, const ProcessingFrameContext&)>;
  // using StatusCallback = std::function<void(StatusCode)>;
  using SlopeStatusCallback = std::function<void(int)>;
  class ElevationMapProcessor {
  public:
    ElevationMapProcessor(ElevationMapConfig config, DrLogger& logger);
    ~ElevationMapProcessor() = default;

    // 处理点云数据
    bool process(const PointCloudConstPtr& cloud_in, const TraOdometry& odom_msg, double motion_info_height,
                 const Eigen::Affine3d& transform, const ProcessingFrameContext& frame_context);
    int getSlopeStatusCode(const SlopeMode& state) const {
      switch (state) {
      case SlopeMode::UPHILL:
        return 1;
      case SlopeMode::DOWNHILL:
        return 2;
      case SlopeMode::FLAT:
      default:
        return 0;
      }
    }

    void simpleGroundObstacleDetection(const PointCloudConstPtr& cloud_origin, PointCloudPtr& obstacle_cloud,
                                       const TraOdometry& odom_msg);
    bool getValidRobotPosition(const TraOdometry& odom_msg, Eigen::Vector3d& valid_robot_pos);
    PointCloudPtr transformObstacleCloudToBaseGravity(const PointCloudPtr& cloud_in_map,
                                                      const TraOdometry& odom_msg) const;
    void evaluateSlopeMode(const TraOdometry& odom_msg, const grid_map::GridMap& elevation_map);

    void filterPointCloud(const PointCloudConstPtr& cloud_in, PointCloudPtr& cloud_out, const TraOdometry& odom_msg);
    void updateMapLocation(const TraOdometry& odom);
    void mapNeedInit();
    bool isMapNeedInit(const TraOdometry& odom);
    void initMapAroundRobotByOdom(const TraOdometry& odom_msg);
    PointCloud::Ptr generateVirtualGroundPoints(double radius, double resolution);
    PointCloud::Ptr transformPointsBaseToMap(const PointCloudConstPtr& cloud_base);
    void removeOutliers(const PointCloudConstPtr& cloud_in, PointCloudPtr& cloud_out);
    void removeOutliersWithOdom(const PointCloudConstPtr& cloud_in, const TraOdometry& odom_msg,
                                PointCloudPtr& cloud_out);

    // 设置结果回调
    void setMapCallback(MapResultCallback cb) {
      map_cb_ = cb;
    }
    void setObstacleCallback(ObstacleResultCallback cb) {
      obstacle_cb_ = cb;
    }
    void setObstacleCloudBaseGravityCallback(ObstacleCloudBaseGravityCallback cb) {
      obstacle_gravity_cb_ = cb;
    }

    // void setStatusCallback(StatusCallback cb) {
    //   status_cb_ = cb;
    // }
    void setSlopeStatusCode(SlopeStatusCallback cb) {
      slope_status_code_cb_ = cb;
    }
    void setProcessedMapCallback(MapResultCallback cb) {
      processed_map_cb_ = cb;
    }

    void setConfig(const ElevationMapConfig& config) {
      config_ = config;
    }
    const ElevationMapConfig& getConfig() const {
      return config_;
    }

  private:
    // 核心算法成员变量
    ElevationMapConfig config_;
    ElevationMap map_;
    DrLogger& logger_;
    TraversabilityEstimator traversability_estimator_;
    Eigen::Affine3d transform_;
    SlopeMode slope_status_code_ = SlopeMode::FLAT;
    TraOdometry last_odom_;

    bool map_initialized_ = false;
    double last_slope_evaluation_time_ = -1000;
    double motion_info_height_ = -1000;
    Eigen::Vector2d current_map_center_;

    // 回调函数对象
    MapResultCallback map_cb_;
    ObstacleResultCallback obstacle_cb_;
    ObstacleCloudBaseGravityCallback obstacle_gravity_cb_;
    // StatusCallback status_cb_;
    SlopeStatusCallback slope_status_code_cb_;
    MapResultCallback processed_map_cb_;
  };

} // namespace elevation_map

#endif
