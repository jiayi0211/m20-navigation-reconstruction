#ifndef ELEVATION_MAP__TRAVERSABILITY_ESTIMATOR_HPP_
#define ELEVATION_MAP__TRAVERSABILITY_ESTIMATOR_HPP_

#include "log4cplus_dr/dr_logger.hpp"
#include "traversability_estimation/config.hpp"
#include "traversability_estimation/types.hpp" // 引入自定义类型 (包含 PointCloud, TraOdometry 等)
#include <grid_map_core/GridMap.hpp>

namespace elevation_map {

class TraversabilityEstimator {
public:
  TraversabilityEstimator(DrLogger& logger, const ElevationMapConfig& config);
  ~TraversabilityEstimator() = default;
  bool process(const grid_map::GridMap& elevation_map,
               const PointCloud::ConstPtr& point_cloud,
               grid_map::GridMap& out_trav_map,
               PointCloud::Ptr& obstacle_cloud,
               const Eigen::Vector3d& robot_pos,
               double current_time);

  /**
   * @brief Compute 2D costmap from elevation map (adds layers in-place).
   *        Layers added: "cost_h", "cost_r", "cost_total"
   *        Reads parameters (weights, window size, dilation, max_cost, cutoff_cost)
   *        from config_ passed at construction.
   * @param elevation_map  Input/output grid map with "elevation" layer.
   * @return true on success.
   */
  bool computeCostmap(grid_map::GridMap& elevation_map) const;

private:
  DrLogger& logger_;
  ElevationMapConfig config_;
  std::vector<float> traversability_mask_;
};

} // namespace elevation_map

#endif
