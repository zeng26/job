#include "stereo_imu_ros2/ros2_common.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "frame_pairer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "stereo_imu_msgs/msg/frame_meta.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace {

struct ImgStub {
    uint32_t width = 0;
    uint32_t height = 0;
    std::string frame_id;
    std::string encoding;
};

struct InfoStub {
    uint32_t width = 0;
    uint32_t height = 0;
    std::string frame_id;
};

struct StampBucket {
    std::deque<ImgStub> imgs;
    std::deque<InfoStub> infos;
    std::deque<stereo_imu_msgs::msg::FrameMeta> metas;
};

struct RxLogRow {
    std::string source;
    uint32_t generation = 0;
    uint32_t sequence = 0;
    int64_t trigger_id = -1;
    std::string clock_id;
    std::string stamp_kind;
    uint64_t driver_ns = 0;
    uint64_t dq_ns = 0;
    int64_t ros_stamp_ns = 0;
    int64_t ros_epoch_offset_ns = 0;
    bool marker_ok = true;
    std::string drop_reason;
    std::string image_source_kind;
};

diagnostic_msgs::msg::KeyValue make_kv(const std::string& k, const std::string& v) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = k;
    kv.value = v;
    return kv;
}

}  // namespace

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("stereo_imu_pair_diagnostics");

    const std::string output_dir = node->declare_parameter<std::string>("output_dir", ".");
    const std::string qos_profile = node->declare_parameter<std::string>("qos_profile", "reliable_record");
    const std::string ordering_mode = node->declare_parameter<std::string>("ordering_mode", "online");
    const int queue_depth = node->declare_parameter<int>("queue_depth", 512);
    const double max_window_ms = node->declare_parameter<double>("max_window_ms", 5.0);
    const double max_wait_ms = node->declare_parameter<double>("max_wait_ms", 60.0);
    const double reorder_hold_ms = node->declare_parameter<double>("reorder_hold_ms", 10.0);
    const double idle_timeout_sec = node->declare_parameter<double>("idle_timeout_sec", 3.5);
    const double startup_timeout_sec = node->declare_parameter<double>("startup_timeout_sec", 20.0);

    sip::PairerConfig pcfg;
    pcfg.max_window_ns = static_cast<uint64_t>(std::llround(max_window_ms * 1e6));
    pcfg.max_wait_ns = static_cast<uint64_t>(std::llround(max_wait_ms * 1e6));
    pcfg.reorder_hold_ns = static_cast<uint64_t>(std::llround(reorder_hold_ms * 1e6));
    sip::FramePairer pairer(pcfg);

    std::vector<sip::PairedResult> pairs;
    std::vector<sip::DroppedSyncEvent> drops;
    std::vector<RxLogRow> rx_rows;
    std::vector<sip::SyncFrame> staged_frames;
    const bool deterministic_merge = (ordering_mode == "deterministic_stamp_merge");

    // Track real cross-topic arrival skew between left and right topics.
    bool have_last_side_dq[2] = {false, false};
    uint64_t last_side_dq[2] = {0, 0};
    double cross_side_max_skew_ms = 0.0;

    // Separate per-side queues keyed by exact ROS stamp_ns preserve duplicate frames too.
    std::map<int64_t, StampBucket> buckets[2];
    uint64_t img_rx[2] = {0, 0};
    uint64_t info_rx[2] = {0, 0};
    uint64_t meta_rx[2] = {0, 0};
    uint64_t triple_matched[2] = {0, 0};
    uint64_t dim_mismatch = 0;
    uint64_t frame_id_mismatch = 0;
    uint64_t stamp_roundtrip_errors = 0;
    std::string image_source_kind;
    int64_t last_epoch_offset_ns = 0;

    uint64_t imu_rx = 0;
    bool imu_have_prev = false;
    int64_t imu_prev_ns = 0;
    uint64_t imu_non_monotonic = 0;
    std::vector<double> imu_dt_ms;

    bool got_any_msg = false;
    auto start_wall = std::chrono::steady_clock::now();
    auto last_msg_wall = start_wall;

    auto tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

    auto touch = [&]() {
        got_any_msg = true;
        last_msg_wall = std::chrono::steady_clock::now();
    };

    auto check_tf_ok = [&]() -> bool {
        const char* targets[] = {
            sip_ros2::kFrameImu,
            sip_ros2::kFrameCamLeftOptical,
            sip_ros2::kFrameCamRightOptical
        };
        for (const char* t : targets) {
            if (!tf_buffer->canTransform(sip_ros2::kFrameBase, t, tf2::TimePointZero)) {
                return false;
            }
        }
        return true;
    };

    auto try_drain_bucket = [&](int sidx, int64_t stamp_ns) {
        auto it = buckets[sidx].find(stamp_ns);
        if (it == buckets[sidx].end()) return;
        StampBucket& b = it->second;
        const std::string expected_fid = (sidx == 0) ? sip_ros2::kFrameCamLeftOptical
                                                     : sip_ros2::kFrameCamRightOptical;
        while (!b.imgs.empty() && !b.infos.empty() && !b.metas.empty()) {
            ImgStub im = b.imgs.front();
            InfoStub ci = b.infos.front();
            stereo_imu_msgs::msg::FrameMeta mt = b.metas.front();
            b.imgs.pop_front();
            b.infos.pop_front();
            b.metas.pop_front();

            ++triple_matched[sidx];
            if (im.width != ci.width || im.height != ci.height) ++dim_mismatch;
            if (im.frame_id != expected_fid || ci.frame_id != expected_fid ||
                mt.header.frame_id != expected_fid) {
                ++frame_id_mismatch;
            }
            const int64_t rec_mono_ns = sip_ros2::ros_stamp_to_mono_ns(
                mt.header.stamp, mt.ros_epoch_offset_ns);
            if (rec_mono_ns != static_cast<int64_t>(mt.dq_ns)) {
                ++stamp_roundtrip_errors;
            }
            last_epoch_offset_ns = mt.ros_epoch_offset_ns;
            if (image_source_kind.empty()) image_source_kind = mt.image_source_kind;

            RxLogRow row;
            row.source = (sidx == 0) ? "left" : "right";
            row.generation = mt.generation;
            row.sequence = mt.sequence;
            row.trigger_id = mt.trigger_id;
            row.clock_id = mt.clock_id;
            row.stamp_kind = mt.stamp_kind;
            row.driver_ns = mt.driver_ns;
            row.dq_ns = mt.dq_ns;
            row.ros_stamp_ns = stamp_ns;
            row.ros_epoch_offset_ns = mt.ros_epoch_offset_ns;
            row.marker_ok = mt.marker_ok;
            row.drop_reason = mt.drop_reason;
            row.image_source_kind = mt.image_source_kind;
            rx_rows.push_back(row);

            const int other = 1 - sidx;
            if (have_last_side_dq[other] && mt.dq_ns > last_side_dq[other]) {
                const double skew_ms = static_cast<double>(mt.dq_ns - last_side_dq[other]) / 1e6;
                if (skew_ms > cross_side_max_skew_ms) cross_side_max_skew_ms = skew_ms;
            }
            have_last_side_dq[sidx] = true;
            last_side_dq[sidx] = mt.dq_ns;

            sip::SyncFrame sf;
            sf.side = (sidx == 0) ? sip::Side::LEFT : sip::Side::RIGHT;
            sf.generation = mt.generation;
            sf.sequence = mt.sequence;
            sf.trigger_id = mt.trigger_id;
            sf.stamp_ns = mt.dq_ns;
            sf.arrive_ns = mt.dq_ns;
            sf.clock_id = mt.clock_id;
            if (deterministic_merge) {
                staged_frames.push_back(sf);
            } else {
                pairer.push(sf, pairs, drops);
            }
        }
        if (b.imgs.empty() && b.infos.empty() && b.metas.empty()) {
            buckets[sidx].erase(it);
        }
    };

    const auto qos = sip_ros2::make_qos_profile(qos_profile, static_cast<size_t>(std::max(1, queue_depth)));

    auto sub_l_img = node->create_subscription<sensor_msgs::msg::Image>(
        sip_ros2::kTopicLeftImage, qos,
        [&](sensor_msgs::msg::Image::ConstSharedPtr msg) {
            touch();
            ++img_rx[0];
            const int64_t ts = sip_ros2::stamp_to_total_ns(msg->header.stamp);
            buckets[0][ts].imgs.push_back({msg->width, msg->height, msg->header.frame_id, msg->encoding});
            try_drain_bucket(0, ts);
        });
    auto sub_l_info = node->create_subscription<sensor_msgs::msg::CameraInfo>(
        sip_ros2::kTopicLeftInfo, qos,
        [&](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
            touch();
            ++info_rx[0];
            const int64_t ts = sip_ros2::stamp_to_total_ns(msg->header.stamp);
            buckets[0][ts].infos.push_back({msg->width, msg->height, msg->header.frame_id});
            try_drain_bucket(0, ts);
        });
    auto sub_l_meta = node->create_subscription<stereo_imu_msgs::msg::FrameMeta>(
        sip_ros2::kTopicLeftMeta, qos,
        [&](stereo_imu_msgs::msg::FrameMeta::ConstSharedPtr msg) {
            touch();
            ++meta_rx[0];
            const int64_t ts = sip_ros2::stamp_to_total_ns(msg->header.stamp);
            buckets[0][ts].metas.push_back(*msg);
            try_drain_bucket(0, ts);
        });

    auto sub_r_img = node->create_subscription<sensor_msgs::msg::Image>(
        sip_ros2::kTopicRightImage, qos,
        [&](sensor_msgs::msg::Image::ConstSharedPtr msg) {
            touch();
            ++img_rx[1];
            const int64_t ts = sip_ros2::stamp_to_total_ns(msg->header.stamp);
            buckets[1][ts].imgs.push_back({msg->width, msg->height, msg->header.frame_id, msg->encoding});
            try_drain_bucket(1, ts);
        });
    auto sub_r_info = node->create_subscription<sensor_msgs::msg::CameraInfo>(
        sip_ros2::kTopicRightInfo, qos,
        [&](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
            touch();
            ++info_rx[1];
            const int64_t ts = sip_ros2::stamp_to_total_ns(msg->header.stamp);
            buckets[1][ts].infos.push_back({msg->width, msg->height, msg->header.frame_id});
            try_drain_bucket(1, ts);
        });
    auto sub_r_meta = node->create_subscription<stereo_imu_msgs::msg::FrameMeta>(
        sip_ros2::kTopicRightMeta, qos,
        [&](stereo_imu_msgs::msg::FrameMeta::ConstSharedPtr msg) {
            touch();
            ++meta_rx[1];
            const int64_t ts = sip_ros2::stamp_to_total_ns(msg->header.stamp);
            buckets[1][ts].metas.push_back(*msg);
            try_drain_bucket(1, ts);
        });

    auto sub_imu = node->create_subscription<sensor_msgs::msg::Imu>(
        sip_ros2::kTopicImu, qos,
        [&](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
            touch();
            ++imu_rx;
            const int64_t ts = sip_ros2::stamp_to_total_ns(msg->header.stamp);
            if (imu_have_prev) {
                if (ts <= imu_prev_ns) ++imu_non_monotonic;
                else imu_dt_ms.push_back(static_cast<double>(ts - imu_prev_ns) / 1e6);
            }
            imu_have_prev = true;
            imu_prev_ns = ts;
        });

    auto pub_diag = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        sip_ros2::kTopicDiagnostics, 10);

    auto publish_diag = [&](bool tf_ok, const std::string& state) {
        const auto& st = pairer.stats();
        diagnostic_msgs::msg::DiagnosticArray arr;
        arr.header.stamp = node->now();
        arr.header.frame_id = sip_ros2::kFrameBase;
        diagnostic_msgs::msg::DiagnosticStatus ds;
        const bool clean = tf_ok && dim_mismatch == 0 && frame_id_mismatch == 0 &&
                           stamp_roundtrip_errors == 0 && imu_non_monotonic == 0;
        ds.level = clean ? diagnostic_msgs::msg::DiagnosticStatus::OK
                         : diagnostic_msgs::msg::DiagnosticStatus::WARN;
        ds.name = "stereo_imu_pair_diagnostics";
        ds.message = state;
        ds.hardware_id = "pair_diagnostics_node";
        ds.values.push_back(make_kv("tf_ok", tf_ok ? "true" : "false"));
        ds.values.push_back(make_kv("stamp_domain", sip_ros2::stamp_domain_name(last_epoch_offset_ns)));
        ds.values.push_back(make_kv("ros_epoch_offset_ns", std::to_string(last_epoch_offset_ns)));
        ds.values.push_back(make_kv("window_ms", std::to_string(max_window_ms)));
        ds.values.push_back(make_kv("left_received", std::to_string(st.left_received)));
        ds.values.push_back(make_kv("right_received", std::to_string(st.right_received)));
        ds.values.push_back(make_kv("valid_pairs", std::to_string(st.valid_pairs)));
        ds.values.push_back(make_kv("pair_rate", std::to_string(st.pair_rate())));
        ds.values.push_back(make_kv("dropped_window_exceeded", std::to_string(st.dropped_window_exceeded)));
        ds.values.push_back(make_kv("dropped_wait_timeout", std::to_string(st.dropped_wait_timeout)));
        ds.values.push_back(make_kv("dropped_duplicate", std::to_string(st.dropped_duplicate)));
        ds.values.push_back(make_kv("dropped_gen_flush", std::to_string(st.dropped_gen_flush)));
        ds.values.push_back(make_kv("imu_rx", std::to_string(imu_rx)));
        ds.values.push_back(make_kv("stamp_roundtrip_errors", std::to_string(stamp_roundtrip_errors)));
        arr.status.push_back(ds);
        pub_diag->publish(arr);
    };

    auto last_diag = std::chrono::steady_clock::now();
    while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        const auto now = std::chrono::steady_clock::now();
        if (now - last_diag >= std::chrono::milliseconds(500)) {
            publish_diag(check_tf_ok(), "running");
            last_diag = now;
        }
        if (got_any_msg) {
            const double idle_s = std::chrono::duration<double>(now - last_msg_wall).count();
            if (idle_s >= idle_timeout_sec) {
                RCLCPP_INFO(node->get_logger(), "Idle timeout %.2fs reached; flushing FramePairer", idle_s);
                break;
            }
        } else {
            const double wait_s = std::chrono::duration<double>(now - start_wall).count();
            if (wait_s >= startup_timeout_sec) {
                RCLCPP_WARN(node->get_logger(), "Startup timeout %.2fs reached with no messages", wait_s);
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    if (deterministic_merge) {
        std::stable_sort(staged_frames.begin(), staged_frames.end(),
                         [](const sip::SyncFrame& a, const sip::SyncFrame& b) {
                             if (a.stamp_ns != b.stamp_ns) return a.stamp_ns < b.stamp_ns;
                             return static_cast<uint8_t>(a.side) < static_cast<uint8_t>(b.side);
                         });
        for (const auto& sf : staged_frames) {
            pairer.push(sf, pairs, drops);
        }
    }
    pairer.flush(pairs, drops);
    const bool tf_ok = check_tf_ok();
    publish_diag(tf_ok, "flushed");

    uint64_t orphan_left = 0, orphan_right = 0;
    for (const auto& kv : buckets[0]) {
        orphan_left += kv.second.imgs.size() + kv.second.infos.size() + kv.second.metas.size();
    }
    for (const auto& kv : buckets[1]) {
        orphan_right += kv.second.imgs.size() + kv.second.infos.size() + kv.second.metas.size();
    }

    // Write received frame log
    {
        std::ofstream ofs(output_dir + "/rx_frames.csv");
        ofs << "source,generation,sequence,trigger_id,clock_id,stamp_kind,driver_ns,dq_ns,"
               "ros_stamp_ns,ros_epoch_offset_ns,marker_ok,drop_reason,image_source_kind\n";
        for (const auto& r : rx_rows) {
            ofs << r.source << "," << r.generation << "," << r.sequence << ","
                << r.trigger_id << "," << r.clock_id << "," << r.stamp_kind << ","
                << r.driver_ns << "," << r.dq_ns << "," << r.ros_stamp_ns << ","
                << r.ros_epoch_offset_ns << "," << (r.marker_ok ? 1 : 0) << ","
                << r.drop_reason << "," << r.image_source_kind << "\n";
        }
    }

    // Write pairs log
    std::vector<double> abs_ms;
    abs_ms.reserve(pairs.size());
    double sum_ms = 0.0;
    {
        std::ofstream pfs(output_dir + "/pairs.csv");
        pfs << "pair_id,gen,left_seq,right_seq,left_ns,right_ns,delta_ns,delta_ms,by_trigger_id\n";
        for (const auto& p : pairs) {
            const double dms = static_cast<double>(p.delta_ns) / 1e6;
            const double ad = std::fabs(dms);
            abs_ms.push_back(ad);
            sum_ms += ad;
            pfs << p.pair_id << "," << p.left.generation << ","
                << p.left.sequence << "," << p.right.sequence << ","
                << p.left.stamp_ns << "," << p.right.stamp_ns << ","
                << p.delta_ns << "," << std::fixed << std::setprecision(4) << dms << ","
                << (p.by_trigger_id ? 1 : 0) << "\n";
        }
    }

    const double mean_ms = abs_ms.empty() ? 0.0 : (sum_ms / static_cast<double>(abs_ms.size()));
    const double max_ms = abs_ms.empty() ? 0.0 : *std::max_element(abs_ms.begin(), abs_ms.end());
    const double imu_dt_p50 = sip_ros2::percentile_nearest_rank(imu_dt_ms, 0.50);
    const double imu_dt_p99 = sip_ros2::percentile_nearest_rank(imu_dt_ms, 0.99);
    const double imu_dt_max = imu_dt_ms.empty() ? 0.0 : *std::max_element(imu_dt_ms.begin(), imu_dt_ms.end());
    const auto& st = pairer.stats();

    {
        std::ofstream ofs(output_dir + "/summary.json");
        ofs << "{\n"
            << "  \"qos_profile\": \"" << sip_ros2::json_escape(qos_profile) << "\",\n"
            << "  \"ordering_mode\": \"" << sip_ros2::json_escape(ordering_mode) << "\",\n"
            << "  \"cross_side_max_skew_ms\": " << std::fixed << std::setprecision(3) << cross_side_max_skew_ms << ",\n"
            << "  \"window_ms\": " << std::fixed << std::setprecision(2) << max_window_ms << ",\n"
            << "  \"max_wait_ms\": " << max_wait_ms << ",\n"
            << "  \"reorder_hold_ms\": " << reorder_hold_ms << ",\n"
            << "  \"stamp_domain\": \"" << sip_ros2::stamp_domain_name(last_epoch_offset_ns) << "\",\n"
            << "  \"ros_epoch_offset_ns\": " << last_epoch_offset_ns << ",\n"
            << "  \"image_source_kind\": \"" << sip_ros2::json_escape(image_source_kind) << "\",\n"
            << "  \"tf_ok\": " << (tf_ok ? "true" : "false") << ",\n"
            << "  \"left_img_rx\": " << img_rx[0] << ",\n"
            << "  \"left_info_rx\": " << info_rx[0] << ",\n"
            << "  \"left_meta_rx\": " << meta_rx[0] << ",\n"
            << "  \"left_triple_matched\": " << triple_matched[0] << ",\n"
            << "  \"right_img_rx\": " << img_rx[1] << ",\n"
            << "  \"right_info_rx\": " << info_rx[1] << ",\n"
            << "  \"right_meta_rx\": " << meta_rx[1] << ",\n"
            << "  \"right_triple_matched\": " << triple_matched[1] << ",\n"
            << "  \"orphan_left_msgs\": " << orphan_left << ",\n"
            << "  \"orphan_right_msgs\": " << orphan_right << ",\n"
            << "  \"dim_mismatch\": " << dim_mismatch << ",\n"
            << "  \"frame_id_mismatch\": " << frame_id_mismatch << ",\n"
            << "  \"stamp_roundtrip_errors\": " << stamp_roundtrip_errors << ",\n"
            << "  \"imu_rx\": " << imu_rx << ",\n"
            << "  \"imu_non_monotonic\": " << imu_non_monotonic << ",\n"
            << "  \"imu_dt_n\": " << imu_dt_ms.size() << ",\n"
            << "  \"imu_dt_p50_ms\": " << std::setprecision(4) << imu_dt_p50 << ",\n"
            << "  \"imu_dt_p99_ms\": " << imu_dt_p99 << ",\n"
            << "  \"imu_dt_max_ms\": " << imu_dt_max << ",\n"
            << "  \"left_received\": " << st.left_received << ",\n"
            << "  \"right_received\": " << st.right_received << ",\n"
            << "  \"valid_pairs\": " << st.valid_pairs << ",\n"
            << "  \"pair_rate\": " << std::setprecision(5) << st.pair_rate() << ",\n"
            << "  \"generation_resets\": " << st.generation_resets << ",\n"
            << "  \"dropped_wrong_clock\": " << st.dropped_wrong_clock << ",\n"
            << "  \"dropped_duplicate\": " << st.dropped_duplicate << ",\n"
            << "  \"dropped_window_exceeded\": " << st.dropped_window_exceeded << ",\n"
            << "  \"dropped_wait_timeout\": " << st.dropped_wait_timeout << ",\n"
            << "  \"dropped_gen_flush\": " << st.dropped_gen_flush << ",\n"
            << "  \"dropped_queue_overflow\": " << st.dropped_queue_overflow << ",\n"
            << "  \"abs_delta_n\": " << abs_ms.size() << ",\n"
            << "  \"abs_delta_mean_ms\": " << std::setprecision(4) << mean_ms << ",\n"
            << "  \"abs_delta_p50_ms\": " << sip_ros2::percentile_nearest_rank(abs_ms, 0.50) << ",\n"
            << "  \"abs_delta_p95_ms\": " << sip_ros2::percentile_nearest_rank(abs_ms, 0.95) << ",\n"
            << "  \"abs_delta_p99_ms\": " << sip_ros2::percentile_nearest_rank(abs_ms, 0.99) << ",\n"
            << "  \"abs_delta_max_ms\": " << max_ms << "\n"
            << "}\n";
    }

    RCLCPP_INFO(node->get_logger(),
                "Summary [win=%.1fms]: L=%llu R=%llu pairs=%llu rate=%.4f "
                "win_drop=%llu timeout=%llu dup=%llu gen_flush=%llu imu=%llu tf_ok=%d rt_err=%llu",
                max_window_ms,
                static_cast<unsigned long long>(st.left_received),
                static_cast<unsigned long long>(st.right_received),
                static_cast<unsigned long long>(st.valid_pairs),
                st.pair_rate(),
                static_cast<unsigned long long>(st.dropped_window_exceeded),
                static_cast<unsigned long long>(st.dropped_wait_timeout),
                static_cast<unsigned long long>(st.dropped_duplicate),
                static_cast<unsigned long long>(st.dropped_gen_flush),
                static_cast<unsigned long long>(imu_rx),
                tf_ok ? 1 : 0,
                static_cast<unsigned long long>(stamp_roundtrip_errors));

    rclcpp::shutdown();
    return (tf_ok && orphan_left == 0 && orphan_right == 0 &&
            dim_mismatch == 0 && frame_id_mismatch == 0 &&
            stamp_roundtrip_errors == 0 && imu_non_monotonic == 0)
               ? 0
               : 1;
}
