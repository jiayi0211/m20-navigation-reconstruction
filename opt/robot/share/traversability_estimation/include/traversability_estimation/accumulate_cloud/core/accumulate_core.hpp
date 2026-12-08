#ifndef ACCUMULATE_CLOUD_CORE_ACCUMULATE_CORE_HPP
#define ACCUMULATE_CLOUD_CORE_ACCUMULATE_CORE_HPP

#include "core/config.hpp"
#include "core/imu/gravity_transformer.hpp"
#include "core/visibility/obstacle_visibility_mask.hpp"
#include "core/voxel_map.hpp"
#include "types/point_types.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cstddef>

namespace accumulate_cloud::core {

struct ObstacleGravityInputFrame {
  Cloud::Ptr obstacle_cloud_cur;
  Eigen::Quaternionf odom_rotation = Eigen::Quaternionf::Identity();
  Eigen::Vector3f odom_position = Eigen::Vector3f::Zero();
  double stamp_sec = -1.0;
};

struct ProcessFrameOutput {
  struct OdomJumpDiagnostics {
    float displacement = 0.0f;
    float rotation = 0.0f;
    float z_displacement = 0.0f;
    bool exceed_displacement = false;
    bool exceed_rotation = false;
    bool exceed_z_displacement = false;
  };

  struct StageTimings {
    double map_transform_ms = -1.0;
    double preprocess_ms = -1.0;
    double integrate_ms = -1.0;
    double rebuild_ms = -1.0;
    double total_core_ms = -1.0;
  };

  struct ObstacleMaskDiagnostics {
    size_t input_points = 0;
    size_t visible_kept = 0;
    size_t blocked_kept = 0;
    size_t out_of_fov_kept = 0;
    double lookup_ms = -1.0;
  };

  Cloud::Ptr cloud_obstacle;
  Cloud::Ptr cloud_obstacle_publish;
  Cloud::Ptr cloud_limit;
  bool odom_jump = false;
  OdomJumpDiagnostics odom_jump_diagnostics;
  StageTimings stage_timings;
  ObstacleMaskDiagnostics obstacle_mask_diagnostics;
};

class AccumulateCore {
public:
  explicit AccumulateCore(const AccumulateCloudConfig &config);

  ProcessFrameOutput
  processObstacleGravityFrame(const ObstacleGravityInputFrame &input);
  void resetAccumulation();

private:
  struct ObstacleModeBodyFilter {
    bool isInsideBody(const PointType &point) const {
      (void)point;
      return false;
    }
  };

  struct ObstacleGravityWorldPose {
    Eigen::Quaternionf rotation_gw = Eigen::Quaternionf::Identity();
    Eigen::Vector3f position_gw = Eigen::Vector3f::Zero();
  };

  static Eigen::Matrix4f getTransform(const Eigen::Quaternionf &rotation,
                                      const Eigen::Vector3f &translation);
  static ObstacleGravityWorldPose
  buildObstacleGravityWorldPoseFromOdom(const Eigen::Quaternionf &odom_rotation,
                                        const Eigen::Vector3f &odom_position);
  static ProcessFrameOutput::OdomJumpDiagnostics
  evaluateJump(const Eigen::Matrix4f &trans, float dis_thres, float rot_thres,
               float z_thres);
  bool isInsideObstacleRemoveBoxXY(const Eigen::Vector3f &point_gravity) const;
  bool
  isInsideObstacleLocalMapBounds(const Eigen::Vector3f &point_gravity) const;
  bool isInsideObstacleOverwriteRegion(const Eigen::Vector3f &point_gravity,
                                       const Eigen::Quaternionf &rot_g2b) const;
  void updateObstacleHistoryVisibility(const Eigen::Quaternionf &rot_g2b,
                                       double now_sec);
  void buildObstacleCurrentCloud(const Eigen::Quaternionf &rot_g2b,
                                 Cloud::Ptr &cloud_out) const;
  void buildObstaclePublishCloud(const Eigen::Quaternionf &rot_g2b,
                                 const Cloud::Ptr &history_cloud);
  void sanitizeObstacleCloud(
      const Cloud::Ptr &cloud_in, const Eigen::Quaternionf &rot_g2b,
      Cloud::Ptr &cloud_out,
      ProcessFrameOutput::ObstacleMaskDiagnostics *mask_diagnostics) const;

private:
  const AccumulateCloudConfig &config_;
  ObstacleVisibilityMask obstacle_visibility_mask_;
  VoxelMap voxel_map_;

  Eigen::Quaternionf obstacle_rotation_gw_last_ =
      Eigen::Quaternionf::Identity();
  Eigen::Vector3f obstacle_position_gw_last_ = Eigen::Vector3f::Zero();
  uint32_t frame_index_ = 0;
  double obstacle_fallback_time_sec_ = 0.0;

  bool is_first_frame_ = true;

  Cloud::Ptr cloud_obstacle_;
  Cloud::Ptr cloud_obstacle_publish_;
  Cloud::Ptr cloud_limit_;
};

} // namespace accumulate_cloud::core

#endif // ACCUMULATE_CLOUD_CORE_ACCUMULATE_CORE_HPP
