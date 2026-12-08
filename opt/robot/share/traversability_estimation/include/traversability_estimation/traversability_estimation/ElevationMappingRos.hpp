#ifndef ELEVATION_MAPPING_ROS_HPP
#define ELEVATION_MAPPING_ROS_HPP

#ifdef ROS2
  #include "drdds/msg/motion_info.hpp"
  #include "grid_map_msgs/msg/grid_map.hpp"
  #include "nav_msgs/msg/odometry.hpp"
  #include "nav_msgs/msg/occupancy_grid.hpp"
  #include "rclcpp/rclcpp.hpp"
  #include "sensor_msgs/msg/point_cloud2.hpp"
  #include "std_msgs/msg/int32.hpp"
  #include <std_msgs/msg/string.hpp>
  #include <tf2_ros/transform_broadcaster.h>
#else
  #include <geometry_msgs/TransformStamped.h>
  #include <grid_map_msgs/GridMap.h>
  #include <nav_msgs/Odometry.h>
  #include <nav_msgs/OccupancyGrid.h>
  #include <ros/ros.h>
  #include <sensor_msgs/PointCloud2.h>
  #include <std_msgs/Int32.h>
  #include <std_msgs/String.h>
  #include <tf2_ros/transform_broadcaster.h>
#endif

#include "traversability_estimation/ElevationMapProcessor.hpp"
#include "traversability_estimation/ObstacleAccumulationAdapter.hpp"
#include "traversability_estimation/config.hpp"
#include "traversability_estimation/status_code.hpp"
#include "traversability_estimation/telemetry_collector.hpp"
#include "traversability_estimation/types.hpp"
#include <memory>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <string>

namespace elevation_map {
#ifdef ROS2
  using RosNode = rclcpp::Node;
  using NodeOptions = const rclcpp::NodeOptions&;

  // 消息类型
  using RosPointCloud2 = sensor_msgs::msg::PointCloud2;
  using Odometry = nav_msgs::msg::Odometry;
  using Int32 = std_msgs::msg::Int32;
  using StringMsg = std_msgs::msg::String;
  using GridMapMsg = grid_map_msgs::msg::GridMap;
  using OccGrid = nav_msgs::msg::OccupancyGrid;
  //   template <typename T> using MsgPtr = std::shared_ptr<T>;
  template <typename T> using MyConstSharedPtr = std::shared_ptr<const T>;

#else
  // ROS1 Types
  using RosNode = ros::NodeHandle;
  using NodeOptions = int; // 占位符，ROS1 构造函数通常无参数或使用 NodeHandle

  // 消息类型
  using RosPointCloud2 = sensor_msgs::PointCloud2;
  using Odometry = nav_msgs::Odometry;
  using Int32 = std_msgs::Int32;
  using StringMsg = std_msgs::String;
  using GridMapMsg = grid_map_msgs::GridMap;
  using OccGrid = nav_msgs::OccupancyGrid;
  //   template <typename T> using MsgPtr = boost::shared_ptr<T>;
  template <typename T> using MyConstSharedPtr = boost::shared_ptr<const T>;
#endif

  // --- 同步策略 ---
  // ROS 1 和 ROS 2 的 message_filters API 非常相似，可以共用
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<RosPointCloud2, Odometry>;

#ifdef ROS2
  // 修复：显式继承 Node，以便使用 create_publisher 等
  class ElevationMappingRos : public rclcpp::Node {
#else
  class ElevationMappingRos {
#endif
  public:
    // 构造函数参数根据版本区分
#ifdef ROS2
    explicit ElevationMappingRos(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
#else
    explicit ElevationMappingRos();
#endif

  private:
    // 1. 核心处理器
    std::unique_ptr<ElevationMapProcessor> processor_;
    std::unique_ptr<ObstacleAccumulationAdapter> accumulation_adapter_;
    Eigen::Affine3d transform_;

    // 2. 配置参数 (从参数服务器读取)
    ElevationMapConfig config_;
    DrLogger logger_{"Basic"};

    // 3. ROS 接口成员 (使用通用别名)
#ifdef ROS1
    ros::NodeHandle private_nh;
#endif

    // --- 订阅者 (Subscribers) ---
    message_filters::Subscriber<RosPointCloud2> cloud_sub_;
    message_filters::Subscriber<Odometry> odom_sub_;
    std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

#ifdef ROS2
    rclcpp::Subscription<Int32>::SharedPtr flag_sub_;
    rclcpp::Subscription<drdds::msg::MotionInfo>::SharedPtr motion_info_sub_;
#else
    ros::Subscriber flag_sub_;
    ros::Subscriber motion_info_sub_;
#endif

    // --- 发布者 (Publishers) ---
#ifdef ROS2
    rclcpp::Publisher<GridMapMsg>::SharedPtr raw_map_pub_;
    rclcpp::Publisher<OccGrid>::SharedPtr occ_grid_pub_;
    rclcpp::Publisher<RosPointCloud2>::SharedPtr obstacle_cloud_pub_;
    rclcpp::Publisher<RosPointCloud2>::SharedPtr obstacle_cloud_base_gravity_pub_;
    rclcpp::Publisher<RosPointCloud2>::SharedPtr accumulated_obstacle_cloud_pub_;
    rclcpp::Publisher<Int32>::SharedPtr status_pub_;
    rclcpp::Publisher<Int32>::SharedPtr accumulation_status_pub_;
    rclcpp::Publisher<Int32>::SharedPtr slope_mode_pub_;
    rclcpp::Publisher<StringMsg>::SharedPtr telemetry_pub_;
    rclcpp::TimerBase::SharedPtr status_code_timer_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
#else
    ros::Publisher raw_map_pub_;
    ros::Publisher occ_grid_pub_;
    ros::Publisher obstacle_cloud_pub_;
    ros::Publisher obstacle_cloud_base_gravity_pub_;
    ros::Publisher accumulated_obstacle_cloud_pub_;
    ros::Publisher status_pub_;
    ros::Publisher accumulation_status_pub_;
    ros::Publisher slope_mode_pub_;
    ros::Publisher telemetry_pub_;
    ros::Timer status_code_timer_;
    tf2_ros::TransformBroadcaster tf_broadcaster_;
#endif

    // 使用通用宏处理时间类型
#ifdef ROS2
    rclcpp::Time last_cloud_time_;
    rclcpp::Time last_odom_time_;
    rclcpp::Time last_sync_callback_time_;
    rclcpp::Time current_processing_stamp_;
#else
    ros::Time last_cloud_time_;
    ros::Time last_odom_time_;
    ros::Time last_sync_callback_time_;
    ros::Time current_processing_stamp_;
#endif

    // --- 状态与缓存 ---
    utils::StatusCode current_status_;
    // 其他成员变量...
    double loop_time_ = -1.0;
    int loop_count_ = 0;
    double motion_info_height_ = -1000;
    double queue_size_ = 10;
    double sensor_timeout_ = 0.5;
    double map_publish_frequency_ = 10.0;
    int consecutive_output_failures_ = 0;
    bool processing_enabled_ = true;
    double last_accumulation_duration_ms_ = 0.0;
    int32_t last_accumulation_status_ = utils::toInt(utils::StatusCode::OK_IDLE_WAIT_SWITCH);

    void configureAccumulation();
    void initializeAccumulation(accumulate_cloud::core::AccumulateCloudConfig config, bool profile_supported,
                                bool strict_config);
    std::string resolveAccumulationResourcePath(const std::string& path) const;
    double nowSeconds();
    double stampSeconds(const MyConstSharedPtr<Odometry>& odom_msg) const;
    void publishGravityTransform(const MyConstSharedPtr<Odometry>& odom_msg);
    bool transformPointCloudFromBaseLinkToMap(const MyConstSharedPtr<RosPointCloud2>& cloud_in,
                                              PointCloudPtr& cloud_out);
    TraOdometry convertOdom(const MyConstSharedPtr<Odometry>& ros_odom);
    void onCloudObserved(const MyConstSharedPtr<RosPointCloud2>& msg);
    void onOdomObserved(const MyConstSharedPtr<Odometry>& msg);
    void onSynced(const MyConstSharedPtr<RosPointCloud2>& cloud_msg, const MyConstSharedPtr<Odometry>& odom_msg);
    void flagCallback(const MyConstSharedPtr<Int32> flag_msg);

#ifdef ROS2
    void motionInfoCallback(const drdds::msg::MotionInfo::SharedPtr msg);
#else
    void motionInfoCallback(const Odometry::ConstPtr& msg);
#endif
    void statusCodeTimerCallback();
    // 结果处理
    void onMapReady(const grid_map::GridMap& map);
    void onProcessedMapReady(const grid_map::GridMap& map);
    void onObstacleReady(const PointCloudPtr& obstacles);
    void onObstacleCloudBaseGravityReady(const PointCloudPtr& obstacles, const ProcessingFrameContext& context);
    void onSlopeStatusReady(int status);
    void onTelemetryTimer();
  };
} // namespace elevation_map

#endif // ELEVATION_MAPPING_ROS_HPP
