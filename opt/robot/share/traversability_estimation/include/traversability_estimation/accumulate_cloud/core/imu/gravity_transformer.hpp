#ifndef ACCUMULATE_CLOUD_CORE_IMU_GRAVITY_TRANSFORMER_HPP
#define ACCUMULATE_CLOUD_CORE_IMU_GRAVITY_TRANSFORMER_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace accumulate_cloud::core {

class GravityFrameTransformer {
public:
  static Eigen::Quaternionf
  gravityToWorldFromImu(const Eigen::Quaternionf &imu_to_world);
  static Eigen::Quaternionf
  bodyToGravityFromImu(const Eigen::Quaternionf &imu_to_world);
  static Eigen::Quaternionf
  bodyToGravityFromOdom(const Eigen::Quaternionf &body_to_world);
  static Eigen::Matrix4f toTransform(const Eigen::Quaternionf &rotation,
                                     const Eigen::Vector3f &translation);
};

} // namespace accumulate_cloud::core

#endif // ACCUMULATE_CLOUD_CORE_IMU_GRAVITY_TRANSFORMER_HPP
