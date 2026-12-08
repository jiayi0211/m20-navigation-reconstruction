#ifndef Localization_MONITOR_H_
#define Localization_MONITOR_H_
#include <cmath>
#include <cstdint>
#include <string>
#include <thread>
#include <Eigen/Dense>
#include "RobotLib/robot_lib.h"

namespace graph_loc {
using namespace robot_lib;

struct LocalModeSupportFrameInfo {
    bool enable{false};
    bool global_reg_prior_inserted{false};
    bool rtk_prior_inserted{false};
    bool lidar_odom_factor_inserted{false};
    double lidar_odom_delta_m{0.0};
    double stamp_sec{0.0};
    bool has_global_reg_matching{false};
    double global_reg_matching_error{-1.0};
    double global_reg_inlier_frac{-1.0};
    double global_reg_unmappable_ratio{-1.0};
};

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/** Compact pose for diagnostic ring buffer (xyz + quaternion). */
struct DiagnosticPose {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double qw{1.0};
    double qx{0.0};
    double qy{0.0};
    double qz{0.0};
    bool valid{false};

    static DiagnosticPose FromMatrix4d(const Eigen::Matrix4d& T) {
        DiagnosticPose p;
        Eigen::Quaterniond q(T.block<3, 3>(0, 0));
        q.normalize();
        p.x = T(0, 3);
        p.y = T(1, 3);
        p.z = T(2, 3);
        p.qw = q.w();
        p.qx = q.x();
        p.qy = q.y();
        p.qz = q.z();
        p.valid = true;
        return p;
    }

    static DiagnosticPose FromPose(const robot_lib::Pose& pose) {
        return FromMatrix4d(pose.toMatrixd());
    }

    double yawDeg() const {
        if (!valid) {
            return 0.0;
        }
        Eigen::Matrix3d R = Eigen::Quaterniond(qw, qx, qy, qz).toRotationMatrix();
        return std::atan2(R(1, 0), R(0, 0)) * 180.0 / M_PI;
    }
};

/**
 * Per-frame localization solve chain kept in memory; flushed to log/CSV on anomaly.
 * Does not store clouds, residuals, or full covariances.
 */
struct DiagnosticFrameRecord {
    double stamp{0.0};
    int seq{-1};
    int mode{0};
    int runtime_mode{1};

    bool global_prior_inserted{false};
    bool rtk_prior_inserted{false};
    bool lidar_odom_factor_inserted{false};
    int admission_streak{0};
    double local_dist_m{0.0};
    double local_elapsed_s{-1.0};
    std::uint8_t total_status{0};

    double frame_ms{0.0};
    double undistort_ms{0.0};
    double downsample_ms{0.0};
    double prior_ms{0.0};
    double odom_ms{0.0};
    double optimize_ms{0.0};

    bool imu_factor_valid{false};
    DiagnosticPose imu_pred_pose;
    double imu_pred_vel[3]{0.0, 0.0, 0.0};
    double imu_pred_bias_acc[3]{0.0, 0.0, 0.0};
    double imu_pred_bias_gyr[3]{0.0, 0.0, 0.0};
    double imu_delta_t{-1.0};
    int imu_sample_count{0};
    double imu_delta_p[3]{0.0, 0.0, 0.0};
    double imu_delta_v[3]{0.0, 0.0, 0.0};
    DiagnosticPose imu_delta_R;  // relative rotation as quaternion pose (t unused)

    bool has_global{false};
    DiagnosticPose global_init;
    DiagnosticPose global_final;
    double global_err{-1.0};
    double global_inlier{-1.0};
    double global_unmap{-1.0};
    bool global_converged{false};
    std::string global_reject_reason;

    bool has_local{false};
    DiagnosticPose local_init;
    DiagnosticPose local_final;
    DiagnosticPose local_between;
    double local_err{-1.0};
    double local_inlier{-1.0};
    double local_delta_m{0.0};

    DiagnosticPose opt_init;
    DiagnosticPose opt_result;
    double opt_init_vel[3]{0.0, 0.0, 0.0};
    double opt_result_vel[3]{0.0, 0.0, 0.0};
    bool opt_fallback{false};
};

class LocalizationMonitor {
public:
    static constexpr std::uint8_t kTotalStatusInit = 7;

    struct DetailStatus {
        std::uint8_t
            total_status;  // 总体状态  0：正常  2：存在一些异常，但不影响功能，可忽略   3：定位丢失，正在自行尝试重定位    4：定位丢失，但为其它模块问题，解决对应模块问题后，定位可自行恢复    5： 定位丢失（或重定位失败），需手动指定初始位姿     6：定位丢失，需重启定位程序     7：初始化中
        struct InputStatus {                // 输入源状态  0：不使用  1：正常使用  2：无数据输入  3：数据异常，不使用
            std::uint8_t lidar;             // 雷达
            std::uint8_t imu;               // imu
            std::uint8_t leg_odom;          // 足式里程计
            std::uint8_t rtk;               // rtk
            std::uint8_t tag;               // 已知绝对位置的各种标记物，包括充电桩反光柱、二维码等等
            std::uint8_t reflective_strip;  // 反光条
        } input_status;

        struct LossStatus {               // 丢失检测状态  0：正常  1：存在异常，但程度不高，仍可运行  2：异常，判断为定位丢失
            std::uint8_t odom_error;          // 帧间里程计误差状态
            std::uint8_t leg_odom_error;      // 与足式里程计误差状态
            std::uint8_t matching_error;      // 点云匹配误差状态
            std::uint8_t pub_error;           // 定位结果发布状态（是否持续有值发布）
            std::uint8_t local_odom_error;    // 局部模式里程计独自支撑超限
        } loss_status;

        struct ExecStatus {                // 执行中的其它状态或异常
            std::uint8_t overtime;         // 处理超时状态  0：正常  1：超时
            std::uint8_t numeric_error;    // 处理过程中数值异常  0：正常  1：数值异常
            std::uint8_t timestamp_error;  // 处理过程中时间戳异常  0：正常  1：时间戳异常（跳变、回退等）
            std::uint8_t mode;             // 运行时定位模式（与 yaml common.mode 无关） 0：全局模式  1：局部模式
        } exec_status;
    };

    struct LocalizationMonitorParam {
        int state_win_size;         // 状态值留存窗口大小
        int error_win_size;         // 状态误差值留存数量窗口大小
        double vel_check_duration;  // 用于判断状态速度值是否异常的时间窗口大小
        double vel_linear_limit;    // 线速度判断阈值大小
        double vel_angular_limit;   // 角速度判断阈值大小

        double vel_error_frac_th;  // 用于状态值判断的时间窗口中，速度误差过大的比例阈值

        bool pose_jump_instant_enable{true};  // true：帧间位姿差分单帧超阈即硬丢失；false：窗口占比判定

        bool zero_vel_enable;      // 是否启用零速检测
        double zero_vel_gyr_th;    // 零速检测陀螺仪阈值 (rad/s)
        double zero_vel_acc_th;    // 零速检测加速度计与重力偏差阈值 (m/s^2)
        double zero_vel_speed_th;  // 零速检测下估计速度判断阈值 (m/s)
        double motion_static_speed_th{0.15};  // IMU运动时估计速度下限 (m/s)，低于判「动而不动」丢失

        double predict_error_check_duration;  // 与imu预测值判断的时间窗口大小
        double error_linear_limit;            // 与imu预测值判断的平移误差阈值（m）
        double error_angular_limit;           // 与imu预测值判断的旋转误差阈值（rad）
        double predict_error_frac_th;         // 用于与imu预测值判断的时间窗口中，误差过大的比例阈值

        int matching_error_win_size;           // 匹配误差数据留存帧数窗口大小
        double matching_error_check_duration;  // 匹配误差数据检查时间窗口
        double matching_error_frac_th;         // 匹配误差数据异常比例阈值
        double matching_error_th;              // 匹配误差阈值
        double inlier_ratio_th;                // 内点比例阈值
        double unmappable_ratio_th{0.3};       // 无地图/区块未加载/核心外点占本帧点数比例上限（监控标准高于全局配准准入）

        double odom_update_time_limit;  // 定位结果更新超时检查阈值

        double found_judge_time_limit;  // [deprecated] 旧软恢复滞回时间，recovery_enable=true 时不使用

        bool recovery_enable{true};
        double recovery_judge_duration{5.0};
        double recovery_timeout{60.0};
        double recovery_matching_error_th{0.15};
        double recovery_inlier_ratio_th{0.90};
        double recovery_unmappable_ratio_th{0.25};
        double recovery_matching_frac_th{0.8};
        int recovery_required_global_frames{3};

        bool auto_reloc;
        double reloc_loss_time;        // 丢失超过一定时间后自动重定位
        double reloc_loss_again_time;  // 恢复定位超过一定时间再次丢失后自动重定位
        double reloc_retry_interval;   // [deprecated] 单次丢失 episode 内不再按间隔重试，保留 yaml 兼容

        bool local_odom_loss_enable{true};
        double local_odom_max_distance_m{100.0};
        double local_odom_max_duration_s{1200.0};
    };

    typedef std::function<void(DetailStatus)> StatusPubFunction;
    typedef std::function<void(std::uint16_t)> ErrorCodePubFunction;
    typedef std::function<bool(robot_lib::State, bool)> RelocFunction;

    LocalizationMonitor(LocalizationMonitorParam& params);
    ~LocalizationMonitor();
    void setStatusPubCallback(StatusPubFunction func);
    void setErrorCodePubCallback(ErrorCodePubFunction func);
    void setRelocCallback(RelocFunction func);

    void pushOdomData(robot_lib::State current_state, robot_lib::State predict_state, bool imu_stationary = false);  // 传入用于定位丢失判断的当前帧定位数据和（与当前帧最接近的）足式里程计数据
    void pushMatchingErrorData(double matching_error_current, double inlier_frac_current,
                               double unmappable_ratio_current = -1.0);  // 传入用于定位丢失判断的匹配误差数据
    void pushLocalModeSupportFrame(const LocalModeSupportFrameInfo& info);
    /** Push one frame of solve-chain diagnostics into the in-memory ring (no disk I/O). */
    void pushDiagnosticFrame(const DiagnosticFrameRecord& record);
    /** Flush ring window to log (and optional CSV) with a reason tag. Safe to call frequently; rate-limited per reason burst. */
    void flushDiagnosticWindow(const char* reason);

    void pushInputStatus(int source, int status);
    void pushExecStatus(int exec, int status);
    void reset();
    void setTotalStatus(int status, double duration);
    void notifyAutoRelocResult(bool success);

    void exit();

private:
    class LocalizationMonitorImpl;
    std::unique_ptr<LocalizationMonitorImpl> pimpl_;
};

}  // namespace graph_loc

#endif  // Localization_MONITOR_H_
