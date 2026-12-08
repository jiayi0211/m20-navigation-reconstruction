#ifndef TRAVERSABILITY_ESTIMATION_OBSTACLE_ACCUMULATION_ADAPTER_HPP
#define TRAVERSABILITY_ESTIMATION_OBSTACLE_ACCUMULATION_ADAPTER_HPP

#include "accumulate_cloud/core/accumulate_core.hpp"
#include "accumulate_cloud/core/config.hpp"
#include "accumulate_cloud/types/point_types.hpp"
#include "traversability_estimation/types.hpp"

#include <Eigen/Geometry>

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

namespace elevation_map {

class ObstacleAccumulationAdapter {
public:
  struct ProcessResult {
    accumulate_cloud::Cloud::Ptr cloud;
    bool odom_jump = false;
    bool invalid_pose = false;
    bool fatal = false;
  };

  ObstacleAccumulationAdapter(accumulate_cloud::core::AccumulateCloudConfig config, bool profile_supported,
                              double now_sec, bool strict_config = false);

  void markCloudObserved(double now_sec);
  void markOdomObserved(double now_sec);
  void markDirectSync(double now_sec);
  ProcessResult process(const PointCloudPtr& obstacles, const ProcessingFrameContext& context);
  void disableForRuntimeError(const std::string& error);
  void setEnabled(bool enabled, double now_sec);
  void reset(double now_sec);

  int32_t evaluateStatus(double now_sec) const;
  bool isInitialized() const;
  bool isEnabled() const;
  std::string initializationError() const;
  const accumulate_cloud::core::AccumulateCloudConfig& config() const;

  static accumulate_cloud::Cloud::Ptr convertToAccumulationCloud(const PointCloudPtr& obstacles);
  static bool gravityToBodyRotation(const Eigen::Quaterniond& body_to_world,
                                    Eigen::Quaterniond& gravity_to_body);

private:
  static constexpr int32_t kOkRunning = 100;
  static constexpr int32_t kOkIdle = 101;
  static constexpr int32_t kCloudTimeout = 1000;
  static constexpr int32_t kOdomTimeout = 1001;
  static constexpr int32_t kDirectSyncStall = 1002;
  static constexpr int32_t kOutputStall = 1004;
  static constexpr int32_t kFatalConfig = 1900;
  static constexpr int32_t kFatalInit = 1901;
  static constexpr int32_t kFatalRuntime = 1902;

  void setFatalLocked(int32_t code, const std::string& error);

  accumulate_cloud::core::AccumulateCloudConfig config_;
  std::unique_ptr<accumulate_cloud::core::AccumulateCore> core_;

  mutable std::mutex mutex_;
  bool initialized_ = false;
  bool enabled_ = false;
  bool cloud_received_ = false;
  bool odom_received_ = false;
  bool sync_received_ = false;
  double input_expect_start_sec_ = 0.0;
  double last_cloud_sec_ = 0.0;
  double last_odom_sec_ = 0.0;
  double last_sync_sec_ = 0.0;
  int consecutive_output_failures_ = 0;
  int32_t sticky_fatal_status_ = 0;
  std::string initialization_error_;
};

} // namespace elevation_map

#endif
