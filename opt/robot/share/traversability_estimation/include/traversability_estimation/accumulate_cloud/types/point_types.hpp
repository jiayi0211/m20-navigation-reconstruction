#ifndef ACCUMULATE_CLOUD_TYPES_POINT_TYPES_HPP
#define ACCUMULATE_CLOUD_TYPES_POINT_TYPES_HPP

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace accumulate_cloud {

using PointType = pcl::PointXYZINormal;
using Cloud = pcl::PointCloud<PointType>;

} // namespace accumulate_cloud

#endif // ACCUMULATE_CLOUD_TYPES_POINT_TYPES_HPP
