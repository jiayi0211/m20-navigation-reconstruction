#ifndef TYPES_HPP
#define TYPES_HPP

#include <Eigen/Dense>
#include <memory>
#include <vector>
// 注意：PCL 的宏定义依赖这些头文件
#include <pcl/pcl_macros.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace elevation_map {
struct EIGEN_ALIGN16 PointXYZ {
  // 使用 PCL_ADD_POINT4D 宏来自动添加 x, y, z 和 padding (保证 16 字节对齐)
  PCL_ADD_POINT4D; // 这会生成 x, y, z, data[4] (padding)

  // 构造函数
  PointXYZ(float x_ = 0, float y_ = 0, float z_ = 0) {
    x = x_;
    y = y_;
    z = z_;
    data[3] = 1.0f; // 齐次坐标的 w 分量，通常设为 1
  }

  // 为了兼容旧代码，保留默认构造函数
  // PointXYZ() : PointXYZ(0, 0, 0) {
  // }
};

// 3. 必须注册你的点云类型

// 4. 修改容器类型：从 std::vector 改为 pcl::PointCloud
// 这是能够使用 pcl::PassThrough 的前提
using PointCloud = pcl::PointCloud<PointXYZ>;
using PointCloudPtr = PointCloud::Ptr;
using PointCloudConstPtr = PointCloud::ConstPtr;

// 通用的位姿/里程计结构，替代 nav_msgs::Odometry
struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0; // 简化为2D朝向
};

struct Twist {
  double linear_x = 0.0;
  double angular_z = 0.0;
};

struct Pose3D {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
};

struct TraOdometry {
  Pose3D pose;
  Twist twist;
  double timestamp = 0.0; // 单位是秒
};

// 通用的Transform结构
struct TraTransform {
  Eigen::Vector3d translation;
  Eigen::Quaterniond rotation;
};

// Source-frame context carried alongside derived outputs. Unlike
// TraOdometry::timestamp, this stamp is the real paired sensor timestamp.
struct ProcessingFrameContext {
  TraTransform odom_transform;
  double source_stamp_sec = 0.0;
};

// 斜坡模式
enum class SlopeMode { FLAT = 0, UPHILL = 1, DOWNHILL = 2 };

} // namespace elevation_map

// ============================================
// 【关键修改】将 PCL 宏定义放在全局作用域（命名空间外）
// ============================================
POINT_CLOUD_REGISTER_POINT_STRUCT(elevation_map::PointXYZ, (float, x, x)(float, y, y)(float, z, z))
// ============================================

#endif
