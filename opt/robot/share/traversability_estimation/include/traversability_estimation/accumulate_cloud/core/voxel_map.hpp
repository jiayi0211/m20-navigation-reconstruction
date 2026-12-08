#ifndef ACCUMULATE_CLOUD_CORE_VOXEL_MAP_HPP
#define ACCUMULATE_CLOUD_CORE_VOXEL_MAP_HPP

#include "core/config.hpp"
#include "types/point_types.hpp"
#include "types/voxel_types.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace accumulate_cloud::core {

namespace voxel_map_defaults {
inline constexpr float kOccGain = 1.0f;
inline constexpr float kPublishScore = 0.6f;
inline constexpr float kScoreCap = 6.0f;
} // namespace voxel_map_defaults

class VoxelMap {
public:
  explicit VoxelMap(const AccumulateCloudConfig &config);

  void clear();
  size_t size() const;

  void transform(const Eigen::Matrix4f &transform);

  template <typename BodyFilter>
  void integrate(const Cloud::Ptr &cloud, uint32_t frame_index,
                 const BodyFilter &body_filter);

  template <typename Predicate> void eraseIf(const Predicate &predicate);

  void rebuildCloud(Cloud::Ptr &cloud_out) const;

  std::unordered_map<VoxelKey, EvidenceVoxel, VoxelKeyHash> &data();
  const std::unordered_map<VoxelKey, EvidenceVoxel, VoxelKeyHash> &data() const;

private:
  void transformImpl(const Eigen::Matrix4f &transform);
  VoxelKey makeVoxelKey(const Eigen::Vector3f &point) const;
  bool isInsideBounds(const Eigen::Vector3f &point, float x_min, float x_max,
                      float y_min, float y_max, float z_min, float z_max) const;

private:
  const AccumulateCloudConfig &config_;
  std::unordered_map<VoxelKey, EvidenceVoxel, VoxelKeyHash> voxel_map_;
  // Scratch maps are reused to reduce allocation churn in integrate/transform.
  // VoxelMap is not thread-safe/reentrant and should be used sequentially.
  std::unordered_map<VoxelKey, EvidenceVoxel, VoxelKeyHash>
      transformed_voxel_map_;
  std::unordered_map<VoxelKey, VoxelAccumulator, VoxelKeyHash>
      current_voxels_scratch_;
};

template <typename BodyFilter>
void VoxelMap::integrate(const Cloud::Ptr &cloud, uint32_t frame_index,
                         const BodyFilter &body_filter) {
  if (!cloud)
    return;

  current_voxels_scratch_.clear();
  if (current_voxels_scratch_.bucket_count() < cloud->points.size()) {
    current_voxels_scratch_.reserve(cloud->points.size());
  }

  for (const auto &point : cloud->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z) || body_filter.isInsideBody(point)) {
      continue;
    }

    const Eigen::Vector3f pos(point.x, point.y, point.z);
    const VoxelKey key = makeVoxelKey(pos);
    auto &acc = current_voxels_scratch_[key];
    acc.sum += pos;
    acc.count += 1;
  }

  if (current_voxels_scratch_.empty())
    return;

  if (voxel_map_.bucket_count() <
      voxel_map_.size() + current_voxels_scratch_.size()) {
    voxel_map_.reserve(voxel_map_.size() + current_voxels_scratch_.size());
  }

  for (const auto &[key, acc] : current_voxels_scratch_) {
    const Eigen::Vector3f mean = acc.sum / static_cast<float>(acc.count);
    auto [it, inserted] = voxel_map_.try_emplace(key);
    EvidenceVoxel &voxel = it->second;
    if (inserted) {
      voxel.position = mean;
    } else {
      const float old_weight =
          std::max(1.0f, static_cast<float>(voxel.hit_count));
      const float new_weight = static_cast<float>(std::max(1, acc.count));
      voxel.position = (voxel.position * old_weight + mean * new_weight) /
                       (old_weight + new_weight);
    }

    voxel.occ_score = std::min(
        voxel_map_defaults::kScoreCap,
        voxel.occ_score + voxel_map_defaults::kOccGain *
                              std::min(3.0f, static_cast<float>(acc.count)));
    voxel.blocked_since_sec = -1.0;
    voxel.last_hit_frame = frame_index;
    voxel.hit_count = std::min<int>(255, voxel.hit_count + acc.count);
  }
}

template <typename Predicate>
void VoxelMap::eraseIf(const Predicate &predicate) {
  for (auto it = voxel_map_.begin(); it != voxel_map_.end();) {
    if (predicate(it->second)) {
      it = voxel_map_.erase(it);
    } else {
      ++it;
    }
  }
}

} // namespace accumulate_cloud::core

#endif // ACCUMULATE_CLOUD_CORE_VOXEL_MAP_HPP
