#ifndef ACCUMULATE_CLOUD_TYPES_VOXEL_TYPES_HPP
#define ACCUMULATE_CLOUD_TYPES_VOXEL_TYPES_HPP

#include <Eigen/Dense>

#include <cstdint>
#include <functional>

namespace accumulate_cloud {

struct VoxelKey {
  int x = 0;
  int y = 0;
  int z = 0;

  bool operator==(const VoxelKey &other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash {
  size_t operator()(const VoxelKey &key) const {
    size_t seed = std::hash<int>{}(key.x);
    seed ^= std::hash<int>{}(key.y) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    seed ^= std::hash<int>{}(key.z) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    return seed;
  }
};

struct EvidenceVoxel {
  Eigen::Vector3f position = Eigen::Vector3f::Zero();
  float occ_score = 0.0f;
  double blocked_since_sec = -1.0;
  uint32_t last_hit_frame = 0;
  uint16_t hit_count = 0;
};

struct VoxelAccumulator {
  Eigen::Vector3f sum = Eigen::Vector3f::Zero();
  int count = 0;
};

} // namespace accumulate_cloud

#endif // ACCUMULATE_CLOUD_TYPES_VOXEL_TYPES_HPP
