#ifndef STEREO_IMU_ROS2_COMMON_HPP
#define STEREO_IMU_ROS2_COMMON_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/qos.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

namespace sip_ros2 {

// Canonical REP-103 / REP-105 frame IDs.
// Never encode sequence numbers or provenance tags into frame_id.
constexpr const char* kFrameBase = "base_link";
constexpr const char* kFrameImu = "imu_link";
constexpr const char* kFrameCamLeftLink = "cam_left_link";
constexpr const char* kFrameCamLeftOptical = "cam_left_optical_frame";
constexpr const char* kFrameCamRightLink = "cam_right_link";
constexpr const char* kFrameCamRightOptical = "cam_right_optical_frame";

// Canonical topics.
constexpr const char* kTopicLeftImage = "/stereo/left/image_raw";
constexpr const char* kTopicLeftInfo = "/stereo/left/camera_info";
constexpr const char* kTopicLeftMeta = "/stereo/left/meta";
constexpr const char* kTopicRightImage = "/stereo/right/image_raw";
constexpr const char* kTopicRightInfo = "/stereo/right/camera_info";
constexpr const char* kTopicRightMeta = "/stereo/right/meta";
constexpr const char* kTopicImu = "/imu/data_raw";
constexpr const char* kTopicDiagnostics = "/diagnostics";

// Nominal uncalibrated stereo baseline (meters) placeholder until W10 calibration.
constexpr double kNominalBaselineM = 0.060;

// Exact invertible timestamp conversion:
//   ros_stamp_ns = mono_ns + ros_epoch_offset_ns
// When ros_epoch_offset_ns == 0, stamp_domain is "monotonic_passthrough" (deterministic,
// zero NTP jumps). When anchored to wall start, stamp_domain is "anchored_realtime".
inline builtin_interfaces::msg::Time mono_ns_to_ros_stamp(uint64_t mono_ns,
                                                          int64_t epoch_offset_ns) {
    int64_t total_ns = static_cast<int64_t>(mono_ns) + epoch_offset_ns;
    builtin_interfaces::msg::Time out;
    if (total_ns <= 0) {
        out.sec = 0;
        out.nanosec = 0;
        return out;
    }
    out.sec = static_cast<int32_t>(total_ns / 1000000000LL);
    out.nanosec = static_cast<uint32_t>(total_ns % 1000000000LL);
    return out;
}

inline int64_t stamp_to_total_ns(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<int64_t>(stamp.sec) * 1000000000LL +
           static_cast<int64_t>(stamp.nanosec);
}

inline int64_t ros_stamp_to_mono_ns(const builtin_interfaces::msg::Time& stamp,
                                    int64_t epoch_offset_ns) {
    return stamp_to_total_ns(stamp) - epoch_offset_ns;
}

inline const char* stamp_domain_name(int64_t epoch_offset_ns) {
    return (epoch_offset_ns == 0) ? "monotonic_passthrough" : "anchored_realtime";
}

inline rclcpp::QoS make_qos_profile(const std::string& profile, size_t depth) {
    if (profile == "sensor_best_effort") {
        rclcpp::QoS qos{rclcpp::KeepLast(depth)};
        qos.best_effort();
        qos.durability_volatile();
        return qos;
    }
    // Default deterministic recording / replay profile.
    rclcpp::QoS qos{rclcpp::KeepLast(depth)};
    qos.reliable();
    qos.durability_volatile();
    return qos;
}

inline sensor_msgs::msg::CameraInfo make_nominal_camera_info(
    const builtin_interfaces::msg::Time& stamp,
    const std::string& frame_id,
    uint32_t width,
    uint32_t height,
    bool is_right) {
    sensor_msgs::msg::CameraInfo ci;
    ci.header.stamp = stamp;
    ci.header.frame_id = frame_id;
    ci.width = width;
    ci.height = height;
    ci.distortion_model = "plumb_bob";
    ci.d = {0.0, 0.0, 0.0, 0.0, 0.0};

    // Nominal pinhole intrinsics scaled to width/height; explicitly uncalibrated until W10.
    const double fx = 600.0 * (static_cast<double>(width) / 640.0);
    const double fy = 600.0 * (static_cast<double>(height) / 480.0);
    const double cx = static_cast<double>(width) * 0.5;
    const double cy = static_cast<double>(height) * 0.5;

    ci.k = {fx, 0.0, cx,
            0.0, fy, cy,
            0.0, 0.0, 1.0};
    ci.r = {1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0};
    const double tx = is_right ? (-fx * kNominalBaselineM) : 0.0;
    ci.p = {fx, 0.0, cx, tx,
            0.0, fy, cy, 0.0,
            0.0, 0.0, 1.0, 0.0};
    return ci;
}

inline geometry_msgs::msg::TransformStamped make_tf(
    const builtin_interfaces::msg::Time& stamp,
    const std::string& parent,
    const std::string& child,
    double tx, double ty, double tz,
    double qx, double qy, double qz, double qw) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = parent;
    tf.child_frame_id = child;
    tf.transform.translation.x = tx;
    tf.transform.translation.y = ty;
    tf.transform.translation.z = tz;
    tf.transform.rotation.x = qx;
    tf.transform.rotation.y = qy;
    tf.transform.rotation.z = qz;
    tf.transform.rotation.w = qw;
    return tf;
}

// Nominal rig extrinsics (uncalibrated placeholders until W10/W12):
//   base_link -> imu_link (identity)
//   base_link -> cam_left_link (x=+0.05, y=+0.03, z=+0.02)
//   base_link -> cam_right_link (x=+0.05, y=-0.03, z=+0.02)  [60 mm baseline]
//   cam_*_link -> cam_*_optical_frame: q = (-0.5, 0.5, -0.5, 0.5)
//     Optical Z -> +X_base (forward), X -> -Y_base (right), Y -> -Z_base (down).
inline std::vector<geometry_msgs::msg::TransformStamped> make_nominal_static_transforms(
    const builtin_interfaces::msg::Time& stamp) {
    std::vector<geometry_msgs::msg::TransformStamped> tfs;
    tfs.push_back(make_tf(stamp, kFrameBase, kFrameImu, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0));
    tfs.push_back(make_tf(stamp, kFrameBase, kFrameCamLeftLink,
                          0.050, +0.5 * kNominalBaselineM, 0.020, 0.0, 0.0, 0.0, 1.0));
    tfs.push_back(make_tf(stamp, kFrameCamLeftLink, kFrameCamLeftOptical,
                          0.0, 0.0, 0.0, -0.5, 0.5, -0.5, 0.5));
    tfs.push_back(make_tf(stamp, kFrameBase, kFrameCamRightLink,
                          0.050, -0.5 * kNominalBaselineM, 0.020, 0.0, 0.0, 0.0, 1.0));
    tfs.push_back(make_tf(stamp, kFrameCamRightLink, kFrameCamRightOptical,
                          0.0, 0.0, 0.0, -0.5, 0.5, -0.5, 0.5));
    return tfs;
}

inline double percentile_nearest_rank(std::vector<double> vals, double q) {
    if (vals.empty()) return 0.0;
    std::sort(vals.begin(), vals.end());
    size_t idx = static_cast<size_t>(std::ceil(q * static_cast<double>(vals.size())));
    if (idx > 0) --idx;
    if (idx >= vals.size()) idx = vals.size() - 1;
    return vals[idx];
}

inline std::string json_escape(const std::string& s) {
    std::ostringstream oss;
    for (char c : s) {
        switch (c) {
            case '"': oss << "\\\""; break;
            case '\\': oss << "\\\\"; break;
            case '\n': oss << "\\n"; break;
            case '\r': oss << "\\r"; break;
            case '\t': oss << "\\t"; break;
            default: oss << c; break;
        }
    }
    return oss.str();
}

}  // namespace sip_ros2

#endif  // STEREO_IMU_ROS2_COMMON_HPP
