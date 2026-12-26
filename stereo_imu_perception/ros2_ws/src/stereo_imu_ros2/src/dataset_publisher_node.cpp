#include "stereo_imu_ros2/ros2_common.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "stereo_imu_msgs/msg/frame_meta.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "w01_frame_types.hpp"

namespace {

uint32_t get_u32_le(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

uint64_t get_u64_le(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= (static_cast<uint64_t>(p[i]) << (8 * i));
    }
    return v;
}

std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> out;
    std::string cur;
    for (char c : line) {
        if (c == '\r' || c == '\n') continue;
        if (c == ',') {
            out.push_back(cur);
            cur.clear();
        } else {
            cur.push_back(c);
        }
    }
    out.push_back(cur);
    return out;
}

int find_col(const std::vector<std::string>& hdr, const std::string& name) {
    for (size_t i = 0; i < hdr.size(); ++i) {
        if (hdr[i] == name) return static_cast<int>(i);
    }
    return -1;
}

struct PackFrame {
    uint32_t generation = 0;
    uint32_t sequence = 0;
    uint32_t v4l2_flags = 0;
    uint32_t bytes_used = 0;
    uint64_t dq_ns = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    bool marker_ok = false;
    std::vector<uint8_t> jpeg;
};

struct ReplayEvent {
    enum class Kind { FRAME, IMU } kind = Kind::FRAME;
    uint64_t arrive_ns = 0;
    // Frame fields
    bool is_right = false;
    uint32_t generation = 1;
    uint32_t sequence = 0;
    int64_t trigger_id = -1;
    std::string clock_id = "monotonic";
    std::string stamp_kind = "driver_soe";
    uint64_t driver_ns = 0;
    uint64_t dq_ns = 0;
    uint32_t bytes_used = 0;
    bool marker_ok = true;
    std::string drop_reason;
    std::string image_source_kind;
    size_t pack_idx = 0;
    bool has_pack_idx = false;
    // IMU fields
    double ax = 0.0, ay = 0.0, az = 9.80665;
    double gx = 0.0, gy = 0.0, gz = 0.0;
};

bool load_mjpgpack(const std::string& path,
                   std::vector<PackFrame>& out,
                   uint32_t& out_w,
                   uint32_t& out_h,
                   size_t& crc_bad_count,
                   size_t max_frames) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) return false;
    uint8_t fhdr[sip::kPackFileHeaderBytes];
    ifs.read(reinterpret_cast<char*>(fhdr), sizeof(fhdr));
    if (ifs.gcount() != static_cast<std::streamsize>(sizeof(fhdr)) ||
        std::memcmp(fhdr, "MJPGPK01", 8) != 0) {
        return false;
    }
    out_w = get_u32_le(fhdr + 12);
    out_h = get_u32_le(fhdr + 16);
    crc_bad_count = 0;

    while (ifs) {
        uint8_t rhdr[sip::kPackRecHeaderBytes];
        ifs.read(reinterpret_cast<char*>(rhdr), sizeof(rhdr));
        if (ifs.gcount() == 0) break;
        if (ifs.gcount() != static_cast<std::streamsize>(sizeof(rhdr)) ||
            std::memcmp(rhdr, "FRM1", 4) != 0) {
            return false;
        }
        PackFrame pf;
        pf.generation = get_u32_le(rhdr + 4);
        pf.sequence = get_u32_le(rhdr + 8);
        pf.v4l2_flags = get_u32_le(rhdr + 12);
        pf.bytes_used = get_u32_le(rhdr + 16);
        const uint32_t buf_len = get_u32_le(rhdr + 20);
        pf.dq_ns = get_u64_le(rhdr + 24);
        const uint32_t exp_crc = get_u32_le(rhdr + 32);
        pf.marker_ok = (get_u32_le(rhdr + 36) != 0);
        pf.width = out_w;
        pf.height = out_h;
        if (pf.bytes_used > buf_len || pf.bytes_used > 16U * 1024U * 1024U) return false;
        pf.jpeg.resize(pf.bytes_used);
        ifs.read(reinterpret_cast<char*>(pf.jpeg.data()), pf.bytes_used);
        if (static_cast<uint32_t>(ifs.gcount()) != pf.bytes_used) return false;
        const uint32_t act_crc = sip::crc32_ieee(pf.jpeg.data(), pf.jpeg.size());
        if (act_crc != exp_crc) {
            ++crc_bad_count;
            continue;
        }
        out.push_back(std::move(pf));
        if (max_frames > 0 && out.size() >= max_frames) break;
    }
    return true;
}

diagnostic_msgs::msg::KeyValue make_kv(const std::string& k, const std::string& v) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = k;
    kv.value = v;
    return kv;
}

}  // namespace

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("stereo_imu_dataset_publisher");

    const std::string mode = node->declare_parameter<std::string>("mode", "dual_csv");
    const std::string input_csv = node->declare_parameter<std::string>("input_csv", "");
    const std::string pack_path = node->declare_parameter<std::string>("pack_path", "");
    const std::string clone_from = node->declare_parameter<std::string>("clone_from_source", "cam0");
    const std::string qos_profile = node->declare_parameter<std::string>("qos_profile", "reliable_record");
    const int queue_depth = node->declare_parameter<int>("queue_depth", 512);
    const std::string meta_json_out = node->declare_parameter<std::string>("meta_json_out", "");

    const int64_t param_epoch_offset = node->declare_parameter<int64_t>("ros_epoch_offset_ns", 0);
    const bool anchor_to_realtime = node->declare_parameter<bool>("anchor_to_realtime", false);
    const double rate_scale = node->declare_parameter<double>("rate_scale", 1.0);
    const int start_delay_ms = node->declare_parameter<int>("start_delay_ms", 2000);
    const int end_hold_ms = node->declare_parameter<int>("end_hold_ms", 1500);

    const double offset_right_ms = node->declare_parameter<double>("offset_right_ms", 0.0);
    const int drop_every_right = node->declare_parameter<int>("drop_every_right", 0);
    const int dup_every_left = node->declare_parameter<int>("dup_every_left", 0);
    const int inject_restart_at = node->declare_parameter<int>("inject_restart_at", 0);
    const int max_frames = node->declare_parameter<int>("max_frames", 0);

    const double imu_rate_hz = node->declare_parameter<double>("imu_rate_hz", 50.0);
    const std::string imu_source = node->declare_parameter<std::string>("imu_source", "synthetic_static_50hz");
    const bool decode_jpeg = node->declare_parameter<bool>("decode_jpeg", true);
    const int placeholder_w = node->declare_parameter<int>("placeholder_width", 64);
    const int placeholder_h = node->declare_parameter<int>("placeholder_height", 48);

    if (input_csv.empty() && pack_path.empty()) {
        RCLCPP_ERROR(node->get_logger(), "At least one of input_csv or pack_path must be set");
        rclcpp::shutdown();
        return 2;
    }

    const auto qos = sip_ros2::make_qos_profile(qos_profile, static_cast<size_t>(std::max(1, queue_depth)));
    auto pub_l_img = node->create_publisher<sensor_msgs::msg::Image>(sip_ros2::kTopicLeftImage, qos);
    auto pub_l_info = node->create_publisher<sensor_msgs::msg::CameraInfo>(sip_ros2::kTopicLeftInfo, qos);
    auto pub_l_meta = node->create_publisher<stereo_imu_msgs::msg::FrameMeta>(sip_ros2::kTopicLeftMeta, qos);
    auto pub_r_img = node->create_publisher<sensor_msgs::msg::Image>(sip_ros2::kTopicRightImage, qos);
    auto pub_r_info = node->create_publisher<sensor_msgs::msg::CameraInfo>(sip_ros2::kTopicRightInfo, qos);
    auto pub_r_meta = node->create_publisher<stereo_imu_msgs::msg::FrameMeta>(sip_ros2::kTopicRightMeta, qos);
    auto pub_imu = node->create_publisher<sensor_msgs::msg::Imu>(sip_ros2::kTopicImu, qos);
    auto pub_diag = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(sip_ros2::kTopicDiagnostics, 10);
    auto tf_broadcaster = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node);

    std::vector<PackFrame> pack_frames;
    uint32_t pack_w = 0, pack_h = 0;
    size_t pack_crc_bad = 0;
    std::string image_source_kind = "csv_placeholder";

    if (mode == "pack_clone") {
        if (pack_path.empty()) {
            RCLCPP_ERROR(node->get_logger(), "mode=pack_clone requires pack_path");
            rclcpp::shutdown();
            return 2;
        }
        if (!load_mjpgpack(pack_path, pack_frames, pack_w, pack_h, pack_crc_bad,
                           max_frames > 0 ? static_cast<size_t>(max_frames) : 0U)) {
            RCLCPP_ERROR(node->get_logger(), "Failed to load mjpgpack: %s", pack_path.c_str());
            rclcpp::shutdown();
            return 1;
        }
        if (pack_frames.empty()) {
            RCLCPP_ERROR(node->get_logger(), "Zero valid frames in mjpgpack: %s", pack_path.c_str());
            rclcpp::shutdown();
            return 1;
        }
        image_source_kind = decode_jpeg ? "mjpgpack_decoded_bgr8" : "mjpgpack_placeholder";
    }

    std::vector<ReplayEvent> frame_events;
    if (mode == "pack_clone") {
        // Optional CSV lookup for driver_ns/stamp_kind enrichment
        std::map<std::pair<uint32_t, uint32_t>, std::pair<uint64_t, std::string>> csv_lookup;
        if (!input_csv.empty()) {
            std::ifstream ifs(input_csv);
            std::string hdr_line;
            if (ifs.is_open() && std::getline(ifs, hdr_line)) {
                auto hdr = split_csv(hdr_line);
                int c_src = find_col(hdr, "source");
                int c_gen = find_col(hdr, "generation");
                int c_seq = find_col(hdr, "sequence");
                int c_drv = find_col(hdr, "driver_ns");
                int c_sk = find_col(hdr, "stamp_kind");
                std::string line;
                while (std::getline(ifs, line)) {
                    if (line.empty()) continue;
                    auto cols = split_csv(line);
                    if (c_src < 0 || c_gen < 0 || c_seq < 0) continue;
                    if (cols.size() <= static_cast<size_t>(std::max({c_src, c_gen, c_seq}))) continue;
                    if (cols[static_cast<size_t>(c_src)] != clone_from) continue;
                    uint32_t g = static_cast<uint32_t>(std::stoul(cols[static_cast<size_t>(c_gen)]));
                    uint32_t s = static_cast<uint32_t>(std::stoul(cols[static_cast<size_t>(c_seq)]));
                    uint64_t drv = (c_drv >= 0 && cols.size() > static_cast<size_t>(c_drv) &&
                                    !cols[static_cast<size_t>(c_drv)].empty())
                                       ? static_cast<uint64_t>(std::stoull(cols[static_cast<size_t>(c_drv)]))
                                       : 0ULL;
                    std::string sk = (c_sk >= 0 && cols.size() > static_cast<size_t>(c_sk))
                                         ? cols[static_cast<size_t>(c_sk)]
                                         : "driver_soe";
                    csv_lookup[{g, s}] = {drv, sk};
                }
            }
        }

        const int64_t off_ns = static_cast<int64_t>(std::llround(offset_right_ms * 1e6));
        for (size_t i = 0; i < pack_frames.size(); ++i) {
            const auto& pf = pack_frames[i];
            const bool restarted = (inject_restart_at > 0 && static_cast<int>(i) >= inject_restart_at);
            const uint32_t out_gen = restarted ? (pf.generation + 1U) : pf.generation;
            const uint32_t out_seq = restarted ? static_cast<uint32_t>(i - static_cast<size_t>(inject_restart_at))
                                               : static_cast<uint32_t>(i);
            uint64_t drv_ns = pf.dq_ns;
            std::string sk = "driver_soe";
            auto it = csv_lookup.find({pf.generation, pf.sequence});
            if (it != csv_lookup.end()) {
                if (it->second.first > 0) drv_ns = it->second.first;
                if (!it->second.second.empty()) sk = it->second.second;
            }

            ReplayEvent le;
            le.kind = ReplayEvent::Kind::FRAME;
            le.is_right = false;
            le.generation = out_gen;
            le.sequence = out_seq;
            le.trigger_id = -1;
            le.clock_id = "monotonic";
            le.stamp_kind = sk;
            le.driver_ns = drv_ns;
            le.dq_ns = pf.dq_ns;
            le.arrive_ns = pf.dq_ns;
            le.bytes_used = pf.bytes_used;
            le.marker_ok = pf.marker_ok;
            le.drop_reason = pf.marker_ok ? "" : "bad_marker";
            le.image_source_kind = image_source_kind;
            le.pack_idx = i;
            le.has_pack_idx = true;
            frame_events.push_back(le);

            if (dup_every_left > 0 && i > 0 && (static_cast<int>(i) % dup_every_left == 0)) {
                frame_events.push_back(le);
            }

            if (!(drop_every_right > 0 && i > 0 && (static_cast<int>(i) % drop_every_right == 0))) {
                ReplayEvent re = le;
                re.is_right = true;
                re.dq_ns = static_cast<uint64_t>(static_cast<int64_t>(pf.dq_ns) + off_ns);
                re.arrive_ns = re.dq_ns;
                re.driver_ns = static_cast<uint64_t>(static_cast<int64_t>(drv_ns) + off_ns);
                frame_events.push_back(re);
            }
        }
    } else if (mode == "dual_csv") {
        std::ifstream ifs(input_csv);
        if (!ifs.is_open()) {
            RCLCPP_ERROR(node->get_logger(), "Cannot open input_csv: %s", input_csv.c_str());
            rclcpp::shutdown();
            return 1;
        }
        std::string hdr_line;
        if (!std::getline(ifs, hdr_line)) {
            RCLCPP_ERROR(node->get_logger(), "Empty input_csv: %s", input_csv.c_str());
            rclcpp::shutdown();
            return 1;
        }
        auto hdr = split_csv(hdr_line);
        const int c_src = find_col(hdr, "source");
        const int c_gen = find_col(hdr, "generation");
        const int c_seq = find_col(hdr, "sequence");
        const int c_trig = find_col(hdr, "trigger_id");
        const int c_clk = find_col(hdr, "clock_id");
        const int c_sk = find_col(hdr, "stamp_kind");
        const int c_drv = find_col(hdr, "driver_ns");
        const int c_dq = find_col(hdr, "dq_ns");
        const int c_bytes = find_col(hdr, "bytes_used");
        const int c_mk = find_col(hdr, "marker_ok");
        const int c_drop = find_col(hdr, "drop_reason");
        if (c_src < 0 || c_gen < 0 || c_seq < 0 || c_clk < 0 || c_dq < 0) {
            RCLCPP_ERROR(node->get_logger(), "Missing required columns in %s", input_csv.c_str());
            rclcpp::shutdown();
            return 1;
        }
        std::string line;
        while (std::getline(ifs, line)) {
            if (line.empty()) continue;
            auto cols = split_csv(line);
            const int need_idx = std::max({c_src, c_gen, c_seq, c_clk, c_dq});
            if (static_cast<int>(cols.size()) <= need_idx) continue;
            const std::string& src = cols[static_cast<size_t>(c_src)];
            if (src != "left" && src != "right") continue;

            ReplayEvent ev;
            ev.kind = ReplayEvent::Kind::FRAME;
            ev.is_right = (src == "right");
            ev.generation = static_cast<uint32_t>(std::stoul(cols[static_cast<size_t>(c_gen)]));
            ev.sequence = static_cast<uint32_t>(std::stoul(cols[static_cast<size_t>(c_seq)]));
            ev.trigger_id = (c_trig >= 0 && cols.size() > static_cast<size_t>(c_trig) &&
                             !cols[static_cast<size_t>(c_trig)].empty())
                                ? static_cast<int64_t>(std::stoll(cols[static_cast<size_t>(c_trig)]))
                                : -1;
            ev.clock_id = cols[static_cast<size_t>(c_clk)];
            ev.stamp_kind = (c_sk >= 0 && cols.size() > static_cast<size_t>(c_sk))
                                ? cols[static_cast<size_t>(c_sk)]
                                : "driver_soe";
            ev.dq_ns = static_cast<uint64_t>(std::stoull(cols[static_cast<size_t>(c_dq)]));
            ev.driver_ns = (c_drv >= 0 && cols.size() > static_cast<size_t>(c_drv) &&
                            !cols[static_cast<size_t>(c_drv)].empty())
                               ? static_cast<uint64_t>(std::stoull(cols[static_cast<size_t>(c_drv)]))
                               : ev.dq_ns;
            ev.arrive_ns = ev.dq_ns;
            ev.bytes_used = (c_bytes >= 0 && cols.size() > static_cast<size_t>(c_bytes) &&
                             !cols[static_cast<size_t>(c_bytes)].empty())
                                ? static_cast<uint32_t>(std::stoul(cols[static_cast<size_t>(c_bytes)]))
                                : 0U;
            ev.marker_ok = (c_mk >= 0 && cols.size() > static_cast<size_t>(c_mk) &&
                            !cols[static_cast<size_t>(c_mk)].empty())
                               ? (cols[static_cast<size_t>(c_mk)] != "0")
                               : true;
            ev.drop_reason = (c_drop >= 0 && cols.size() > static_cast<size_t>(c_drop))
                                 ? cols[static_cast<size_t>(c_drop)]
                                 : "";
            ev.image_source_kind = "csv_placeholder";
            frame_events.push_back(ev);
        }
    } else {
        RCLCPP_ERROR(node->get_logger(), "Unknown mode: %s (expected dual_csv or pack_clone)", mode.c_str());
        rclcpp::shutdown();
        return 2;
    }

    if (frame_events.empty()) {
        RCLCPP_ERROR(node->get_logger(), "No frames loaded to publish");
        rclcpp::shutdown();
        return 1;
    }

    std::stable_sort(frame_events.begin(), frame_events.end(),
                     [](const ReplayEvent& a, const ReplayEvent& b) {
                         return a.arrive_ns < b.arrive_ns;
                     });

    const uint64_t min_mono_ns = frame_events.front().arrive_ns;
    const uint64_t max_mono_ns = frame_events.back().arrive_ns;

    int64_t epoch_offset_ns = param_epoch_offset;
    if (anchor_to_realtime) {
        const auto wall_now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::system_clock::now().time_since_epoch())
                                     .count();
        epoch_offset_ns = wall_now_ns - static_cast<int64_t>(min_mono_ns);
    }

    // Build deterministic synthetic 50 Hz IMU timeline aligned to same CLOCK_MONOTONIC domain.
    std::vector<ReplayEvent> timeline = frame_events;
    uint64_t expected_imu = 0;
    if (imu_rate_hz > 0.0) {
        const uint64_t step_ns = static_cast<uint64_t>(std::llround(1e9 / imu_rate_hz));
        std::mt19937 rng(20261226U);
        std::normal_distribution<double> accel_noise(0.0, 0.015);
        std::normal_distribution<double> gyro_noise(0.0, 0.002);
        for (uint64_t t = min_mono_ns; t <= max_mono_ns; t += step_ns) {
            ReplayEvent ie;
            ie.kind = ReplayEvent::Kind::IMU;
            ie.arrive_ns = t;
            ie.dq_ns = t;
            ie.ax = accel_noise(rng);
            ie.ay = accel_noise(rng);
            ie.az = 9.80665 + accel_noise(rng);
            ie.gx = gyro_noise(rng);
            ie.gy = gyro_noise(rng);
            ie.gz = gyro_noise(rng);
            timeline.push_back(ie);
            ++expected_imu;
        }
        std::stable_sort(timeline.begin(), timeline.end(),
                         [](const ReplayEvent& a, const ReplayEvent& b) {
                             return a.arrive_ns < b.arrive_ns;
                         });
    }

    uint64_t expected_left = 0, expected_right = 0;
    for (const auto& ev : frame_events) {
        if (ev.is_right) ++expected_right;
        else ++expected_left;
    }

    // Pre-decode pack frames when requested so publish pacing isn't skewed by JPEG decode jitter.
    std::vector<cv::Mat> decoded_mats;
    if (mode == "pack_clone" && decode_jpeg) {
        decoded_mats.resize(pack_frames.size());
        for (size_t i = 0; i < pack_frames.size(); ++i) {
            cv::Mat buf(1, static_cast<int>(pack_frames[i].jpeg.size()), CV_8UC1, pack_frames[i].jpeg.data());
            decoded_mats[i] = cv::imdecode(buf, cv::IMREAD_COLOR);
            if (decoded_mats[i].empty()) {
                RCLCPP_ERROR(node->get_logger(), "JPEG decode failed at pack index %zu (seq=%u)",
                             i, pack_frames[i].sequence);
                rclcpp::shutdown();
                return 1;
            }
        }
    }

    const uint32_t out_w = (mode == "pack_clone" && decode_jpeg) ? pack_w : static_cast<uint32_t>(placeholder_w);
    const uint32_t out_h = (mode == "pack_clone" && decode_jpeg) ? pack_h : static_cast<uint32_t>(placeholder_h);

    auto publish_diag = [&](uint64_t pub_l, uint64_t pub_r, uint64_t pub_imu, const std::string& state) {
        diagnostic_msgs::msg::DiagnosticArray arr;
        arr.header.stamp = sip_ros2::mono_ns_to_ros_stamp(max_mono_ns, epoch_offset_ns);
        arr.header.frame_id = sip_ros2::kFrameBase;
        diagnostic_msgs::msg::DiagnosticStatus st;
        st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        st.name = "stereo_imu_dataset_publisher";
        st.message = state;
        st.hardware_id = "replay_node";
        st.values.push_back(make_kv("mode", mode));
        st.values.push_back(make_kv("stamp_domain", sip_ros2::stamp_domain_name(epoch_offset_ns)));
        st.values.push_back(make_kv("ros_epoch_offset_ns", std::to_string(epoch_offset_ns)));
        st.values.push_back(make_kv("image_source_kind", image_source_kind));
        st.values.push_back(make_kv("imu_source", imu_source));
        st.values.push_back(make_kv("calibration_status", "uncalibrated_nominal"));
        st.values.push_back(make_kv("qos_profile", qos_profile));
        st.values.push_back(make_kv("published_left", std::to_string(pub_l)));
        st.values.push_back(make_kv("published_right", std::to_string(pub_r)));
        st.values.push_back(make_kv("published_imu", std::to_string(pub_imu)));
        st.values.push_back(make_kv("pack_crc_bad", std::to_string(pack_crc_bad)));
        arr.status.push_back(st);
        pub_diag->publish(arr);
    };

    // Publish static TF immediately (transient local durability).
    const auto tf_stamp = sip_ros2::mono_ns_to_ros_stamp(min_mono_ns, epoch_offset_ns);
    tf_broadcaster->sendTransform(sip_ros2::make_nominal_static_transforms(tf_stamp));

    RCLCPP_INFO(node->get_logger(),
                "Prepared mode=%s left=%llu right=%llu imu=%llu span=%.3fs img=%ux%u (%s) "
                "stamp_domain=%s offset_ns=%lld start_delay=%dms rate_scale=%.2f",
                mode.c_str(),
                static_cast<unsigned long long>(expected_left),
                static_cast<unsigned long long>(expected_right),
                static_cast<unsigned long long>(expected_imu),
                static_cast<double>(max_mono_ns - min_mono_ns) / 1e9,
                out_w, out_h, image_source_kind.c_str(),
                sip_ros2::stamp_domain_name(epoch_offset_ns),
                static_cast<long long>(epoch_offset_ns),
                start_delay_ms, rate_scale);

    // Give subscribers / ros2 bag record time to complete DDS discovery.
    const auto wait_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(start_delay_ms);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < wait_end) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    const double safe_rate = (rate_scale > 0.05) ? rate_scale : 1.0;
    const auto play_t0 = std::chrono::steady_clock::now();
    uint64_t pub_l_cnt = 0, pub_r_cnt = 0, pub_imu_cnt = 0;

    for (const auto& ev : timeline) {
        if (!rclcpp::ok()) break;
        const int64_t rel_ns = static_cast<int64_t>(
            static_cast<double>(ev.arrive_ns - min_mono_ns) / safe_rate);
        const auto target = play_t0 + std::chrono::nanoseconds(rel_ns);
        while (rclcpp::ok()) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= target) break;
            const auto rem = target - now;
            if (rem > std::chrono::milliseconds(5)) {
                rclcpp::spin_some(node);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            } else {
                std::this_thread::sleep_until(target);
                break;
            }
        }

        const auto stamp = sip_ros2::mono_ns_to_ros_stamp(ev.dq_ns, epoch_offset_ns);
        if (ev.kind == ReplayEvent::Kind::IMU) {
            sensor_msgs::msg::Imu im;
            im.header.stamp = stamp;
            im.header.frame_id = sip_ros2::kFrameImu;
            // 6-axis ICM-20608 convention: orientation not provided (covariance[0] = -1).
            im.orientation_covariance[0] = -1.0;
            im.angular_velocity.x = ev.gx;
            im.angular_velocity.y = ev.gy;
            im.angular_velocity.z = ev.gz;
            im.angular_velocity_covariance = {4e-6, 0.0, 0.0, 0.0, 4e-6, 0.0, 0.0, 0.0, 4e-6};
            im.linear_acceleration.x = ev.ax;
            im.linear_acceleration.y = ev.ay;
            im.linear_acceleration.z = ev.az;
            im.linear_acceleration_covariance = {2.25e-4, 0.0, 0.0, 0.0, 2.25e-4, 0.0, 0.0, 0.0, 2.25e-4};
            pub_imu->publish(im);
            ++pub_imu_cnt;
        } else {
            const std::string frame_id = ev.is_right ? sip_ros2::kFrameCamRightOptical
                                                     : sip_ros2::kFrameCamLeftOptical;
            sensor_msgs::msg::Image img;
            img.header.stamp = stamp;
            img.header.frame_id = frame_id;
            img.is_bigendian = 0;

            if (ev.has_pack_idx && decode_jpeg) {
                const cv::Mat& mat = decoded_mats[ev.pack_idx];
                img.height = static_cast<uint32_t>(mat.rows);
                img.width = static_cast<uint32_t>(mat.cols);
                img.encoding = "bgr8";
                img.step = static_cast<uint32_t>(mat.cols * 3);
                const size_t nbytes = static_cast<size_t>(img.step) * img.height;
                img.data.resize(nbytes);
                if (mat.isContinuous()) {
                    std::memcpy(img.data.data(), mat.data, nbytes);
                } else {
                    for (int r = 0; r < mat.rows; ++r) {
                        std::memcpy(img.data.data() + static_cast<size_t>(r) * img.step,
                                    mat.ptr(r), img.step);
                    }
                }
            } else {
                img.height = out_h;
                img.width = out_w;
                img.encoding = "mono8";
                img.step = out_w;
                const uint8_t val = static_cast<uint8_t>((ev.sequence * 7U + (ev.is_right ? 128U : 0U)) & 0xFFU);
                img.data.assign(static_cast<size_t>(out_w) * out_h, val);
            }

            auto ci = sip_ros2::make_nominal_camera_info(stamp, frame_id, img.width, img.height, ev.is_right);

            stereo_imu_msgs::msg::FrameMeta meta;
            meta.header.stamp = stamp;
            meta.header.frame_id = frame_id;
            meta.source = ev.is_right ? "right" : "left";
            meta.generation = ev.generation;
            meta.sequence = ev.sequence;
            meta.trigger_id = ev.trigger_id;
            meta.clock_id = ev.clock_id;
            meta.stamp_kind = ev.stamp_kind;
            meta.driver_ns = ev.driver_ns;
            meta.dq_ns = ev.dq_ns;
            meta.ros_epoch_offset_ns = epoch_offset_ns;
            meta.bytes_used = ev.bytes_used;
            meta.marker_ok = ev.marker_ok;
            meta.drop_reason = ev.drop_reason;
            meta.image_source_kind = ev.image_source_kind;

            // Publish CameraInfo & Meta right before Image (same header.stamp & frame_id).
            if (ev.is_right) {
                pub_r_info->publish(ci);
                pub_r_meta->publish(meta);
                pub_r_img->publish(img);
                ++pub_r_cnt;
            } else {
                pub_l_info->publish(ci);
                pub_l_meta->publish(meta);
                pub_l_img->publish(img);
                ++pub_l_cnt;
            }
        }

        if ((pub_l_cnt + pub_r_cnt) % 50 == 0 && (pub_l_cnt + pub_r_cnt) > 0) {
            publish_diag(pub_l_cnt, pub_r_cnt, pub_imu_cnt, "publishing");
        }
        rclcpp::spin_some(node);
    }

    publish_diag(pub_l_cnt, pub_r_cnt, pub_imu_cnt, "completed");

    if (!meta_json_out.empty()) {
        std::ofstream ofs(meta_json_out);
        if (ofs.is_open()) {
            ofs << "{\n"
                << "  \"mode\": \"" << sip_ros2::json_escape(mode) << "\",\n"
                << "  \"input_csv\": \"" << sip_ros2::json_escape(input_csv) << "\",\n"
                << "  \"pack_path\": \"" << sip_ros2::json_escape(pack_path) << "\",\n"
                << "  \"image_source_kind\": \"" << sip_ros2::json_escape(image_source_kind) << "\",\n"
                << "  \"imu_source\": \"" << sip_ros2::json_escape(imu_source) << "\",\n"
                << "  \"calibration_status\": \"uncalibrated_nominal\",\n"
                << "  \"qos_profile\": \"" << sip_ros2::json_escape(qos_profile) << "\",\n"
                << "  \"stamp_domain\": \"" << sip_ros2::stamp_domain_name(epoch_offset_ns) << "\",\n"
                << "  \"ros_epoch_offset_ns\": " << epoch_offset_ns << ",\n"
                << "  \"min_mono_ns\": " << min_mono_ns << ",\n"
                << "  \"max_mono_ns\": " << max_mono_ns << ",\n"
                << "  \"offset_right_ms\": " << std::fixed << std::setprecision(2) << offset_right_ms << ",\n"
                << "  \"drop_every_right\": " << drop_every_right << ",\n"
                << "  \"dup_every_left\": " << dup_every_left << ",\n"
                << "  \"inject_restart_at\": " << inject_restart_at << ",\n"
                << "  \"width\": " << out_w << ",\n"
                << "  \"height\": " << out_h << ",\n"
                << "  \"pack_crc_bad\": " << pack_crc_bad << ",\n"
                << "  \"published_left\": " << pub_l_cnt << ",\n"
                << "  \"published_right\": " << pub_r_cnt << ",\n"
                << "  \"published_imu\": " << pub_imu_cnt << "\n"
                << "}\n";
        }
    }

    RCLCPP_INFO(node->get_logger(), "Finished publishing left=%llu right=%llu imu=%llu; holding %dms",
                static_cast<unsigned long long>(pub_l_cnt),
                static_cast<unsigned long long>(pub_r_cnt),
                static_cast<unsigned long long>(pub_imu_cnt),
                end_hold_ms);

    const auto hold_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(end_hold_ms);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < hold_end) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    rclcpp::shutdown();
    return 0;
}
