#ifndef ACCUMULATE_CLOUD_CORE_VISIBILITY_OBSTACLE_VISIBILITY_MASK_HPP
#define ACCUMULATE_CLOUD_CORE_VISIBILITY_OBSTACLE_VISIBILITY_MASK_HPP

#include "core/config.hpp"

#include <Eigen/Dense>

#include <cstdint>
#include <string>
#include <vector>

namespace accumulate_cloud::core {

enum class ObstacleMaskStatus {
  kDisabled,
  kVisible,
  kBlocked,
  kOutOfFov,
};

class ObstacleVisibilityMask {
public:
  explicit ObstacleVisibilityMask(const ObstacleVisibilityMaskConfig &config);

  bool enabled() const { return enabled_; }
  ObstacleMaskStatus lookup(const Eigen::Vector3f &point_body_m) const;
  bool keepInputPoint(const Eigen::Vector3f &point_body_m) const;
  bool countsAsCoverage(const Eigen::Vector3f &point_body_m) const;
  const std::string &loadError() const { return load_error_; }

private:
  enum class AngleConvention {
    kAiry,
    kMid360,
    kHesaiJt128,
  };

  struct MaskMetadata {
    std::string yaml_file;
    std::string data_file;
    std::vector<uint8_t> data;
    int azimuth_bins = 0;
    int elevation_bins = 0;
    float azimuth_min_deg = 0.0f;
    float azimuth_max_deg = 360.0f;
    float elevation_min_deg = 0.0f;
    float elevation_max_deg = 90.0f;
    float rxy_mm = 10.02f;
    float rz_mm = 45.32f;
    AngleConvention angle_convention = AngleConvention::kAiry;
    Eigen::Vector3f jt128_optical_center_az0_mm =
        Eigen::Vector3f(-7.6f, 13.67f, 12.74f);
    float candidate_sin_elevation_min = -1.0f;
    float candidate_sin_elevation_max = 1.0f;
    bool native_origin = false;
  };

  struct RuntimeLidar {
    std::string id;
    std::string side;
    Eigen::Vector3f t_body_lidar_mm = Eigen::Vector3f::Zero();
    Eigen::Matrix3f r_lidar_body = Eigen::Matrix3f::Identity();
    Eigen::Vector3f z_axis_body = Eigen::Vector3f::UnitZ();
    float out_of_fov_min_x_m = 0.0f;
    float out_of_fov_max_x_m = 0.0f;
  };

  bool load(std::string &error);
  bool isLookupCandidate(const RuntimeLidar &lidar,
                         const Eigen::Vector3f &point_body_m) const;
  ObstacleMaskStatus lookupAcrossAll(const Eigen::Vector3f &point_body_m) const;
  ObstacleMaskStatus lookupInMask(const RuntimeLidar &lidar,
                                  const Eigen::Vector3f &point_body_m) const;

  const ObstacleVisibilityMaskConfig config_;
  bool enabled_ = false;
  std::string load_error_;
  MaskMetadata mask_;
  std::vector<RuntimeLidar> lidars_;
  size_t front_lidar_index_ = 0;
  size_t rear_lidar_index_ = 0;
  float azimuth_step_deg_ = 0.0f;
  float elevation_step_deg_ = 0.0f;
};

} // namespace accumulate_cloud::core

#endif // ACCUMULATE_CLOUD_CORE_VISIBILITY_OBSTACLE_VISIBILITY_MASK_HPP
