#include "stereo_imu_ros2/ros2_common.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <set>
#include <string>
#include <sys/resource.h>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "w01_frame_types.hpp"

namespace {

constexpr uint32_t kBenchMagic = 0x57313730U;  // "W170"
constexpr const char* kTopicW17Image = "/w17/left/image_raw";

inline uint64_t mono_now_ns() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

inline double rusage_cpu_sec() {
    struct rusage ru;
    getrusage(RUSAGE_SELF, &ru);
    const double u = static_cast<double>(ru.ru_utime.tv_sec) +
                     static_cast<double>(ru.ru_utime.tv_usec) * 1e-6;
    const double s = static_cast<double>(ru.ru_stime.tv_sec) +
                     static_cast<double>(ru.ru_stime.tv_usec) * 1e-6;
    return u + s;
}

inline uint32_t get_u32_le(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

inline uint64_t get_u64_le(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= (static_cast<uint64_t>(p[i]) << (8 * i));
    }
    return v;
}

inline void write_header_tag(uint8_t* dst, uint32_t seq, uint64_t ptr_val) {
    sip::put_u32_le(dst, kBenchMagic);
    sip::put_u32_le(dst + 4, seq);
    sip::put_u64_le(dst + 8, ptr_val);
}

inline bool read_header_tag(const std::vector<uint8_t>& data, uint32_t& seq, uint64_t& pub_ptr) {
    if (data.size() < 16) return false;
    if (get_u32_le(data.data()) != kBenchMagic) return false;
    seq = get_u32_le(data.data() + 4);
    pub_ptr = get_u64_le(data.data() + 8);
    return true;
}

rclcpp::QoS make_w17_qos(const std::string& reliability, size_t depth) {
    rclcpp::QoS qos{rclcpp::KeepLast(std::max<size_t>(1, depth))};
    if (reliability == "best_effort") {
        qos.best_effort();
    } else {
        qos.reliable();
    }
    // Volatile is required for intra-process unique_ptr zero-copy in ROS 2 Humble.
    qos.durability_volatile();
    return qos;
}

std::vector<std::vector<uint8_t>> load_bgr_pool(const std::string& pack_path,
                                                uint32_t& out_w,
                                                uint32_t& out_h,
                                                size_t max_pool) {
    std::vector<std::vector<uint8_t>> pool;
    out_w = 640;
    out_h = 480;
    if (pack_path.empty()) {
        std::vector<uint8_t> synth(static_cast<size_t>(out_w) * out_h * 3, 114);
        pool.push_back(std::move(synth));
        return pool;
    }

    std::ifstream ifs(pack_path, std::ios::binary);
    if (!ifs.is_open()) {
        throw std::runtime_error("Cannot open pack_path: " + pack_path);
    }
    uint8_t fhdr[sip::kPackFileHeaderBytes];
    ifs.read(reinterpret_cast<char*>(fhdr), sizeof(fhdr));
    if (ifs.gcount() != static_cast<std::streamsize>(sizeof(fhdr)) ||
        std::memcmp(fhdr, "MJPGPK01", 8) != 0) {
        throw std::runtime_error("Invalid MJPGPK01 header");
    }
    out_w = get_u32_le(fhdr + 12);
    out_h = get_u32_le(fhdr + 16);

    while (ifs && pool.size() < max_pool) {
        uint8_t rhdr[sip::kPackRecHeaderBytes];
        ifs.read(reinterpret_cast<char*>(rhdr), sizeof(rhdr));
        if (ifs.gcount() == 0) break;
        if (ifs.gcount() != static_cast<std::streamsize>(sizeof(rhdr)) ||
            std::memcmp(rhdr, "FRM1", 4) != 0) {
            break;
        }
        const uint32_t bytes_used = get_u32_le(rhdr + 16);
        const uint32_t buf_len = get_u32_le(rhdr + 20);
        const uint32_t exp_crc = get_u32_le(rhdr + 32);
        const bool marker_ok = (get_u32_le(rhdr + 36) != 0);
        if (bytes_used > buf_len || bytes_used > 16U * 1024U * 1024U) break;
        std::vector<uint8_t> jpeg(bytes_used);
        ifs.read(reinterpret_cast<char*>(jpeg.data()), bytes_used);
        if (static_cast<uint32_t>(ifs.gcount()) != bytes_used) break;
        if (!marker_ok || sip::crc32_ieee(jpeg.data(), jpeg.size()) != exp_crc) continue;

        cv::Mat raw(1, static_cast<int>(jpeg.size()), CV_8UC1, jpeg.data());
        cv::Mat bgr = cv::imdecode(raw, cv::IMREAD_COLOR);
        if (bgr.empty()) continue;
        const size_t nbytes = static_cast<size_t>(bgr.cols) * bgr.rows * 3;
        std::vector<uint8_t> buf(nbytes);
        if (bgr.isContinuous()) {
            std::memcpy(buf.data(), bgr.data, nbytes);
        } else {
            const size_t step = static_cast<size_t>(bgr.cols) * 3;
            for (int r = 0; r < bgr.rows; ++r) {
                std::memcpy(buf.data() + static_cast<size_t>(r) * step, bgr.ptr(r), step);
            }
        }
        pool.push_back(std::move(buf));
    }
    if (pool.empty()) {
        throw std::runtime_error("Zero valid decoded frames loaded from " + pack_path);
    }
    return pool;
}

struct SubRow {
    uint32_t seq = 0;
    uint64_t pub_ns = 0;
    uint64_t rx_ns = 0;
    double age_ms = 0.0;
    bool expired = false;
    bool stalled_after = false;
    bool ptr_match = false;
};

struct PubStats {
    uint32_t sent = 0;
    double wall_sec = 0.0;
    double cpu_sec = 0.0;
    double cpu_pct = 0.0;
    std::vector<double> period_ms;
    std::vector<double> call_ms;
};

void write_pub_json(const std::string& path,
                    const std::string& case_id,
                    const std::string& transport,
                    const std::string& reliability,
                    int depth,
                    double fps,
                    const PubStats& ps) {
    const double period_max = ps.period_ms.empty() ? 0.0
        : *std::max_element(ps.period_ms.begin(), ps.period_ms.end());
    const double call_max = ps.call_ms.empty() ? 0.0
        : *std::max_element(ps.call_ms.begin(), ps.call_ms.end());
    std::ofstream ofs(path);
    ofs << "{\n"
        << "  \"case_id\": \"" << sip_ros2::json_escape(case_id) << "\",\n"
        << "  \"transport\": \"" << sip_ros2::json_escape(transport) << "\",\n"
        << "  \"reliability\": \"" << sip_ros2::json_escape(reliability) << "\",\n"
        << "  \"depth\": " << depth << ",\n"
        << "  \"target_fps\": " << std::fixed << std::setprecision(2) << fps << ",\n"
        << "  \"sent_frames\": " << ps.sent << ",\n"
        << "  \"wall_sec\": " << std::setprecision(4) << ps.wall_sec << ",\n"
        << "  \"cpu_sec\": " << std::setprecision(4) << ps.cpu_sec << ",\n"
        << "  \"cpu_pct\": " << std::setprecision(2) << ps.cpu_pct << ",\n"
        << "  \"pub_period_n\": " << ps.period_ms.size() << ",\n"
        << "  \"pub_period_p50_ms\": " << std::setprecision(4) << sip_ros2::percentile_nearest_rank(ps.period_ms, 0.50) << ",\n"
        << "  \"pub_period_p99_ms\": " << sip_ros2::percentile_nearest_rank(ps.period_ms, 0.99) << ",\n"
        << "  \"pub_period_max_ms\": " << period_max << ",\n"
        << "  \"pub_call_n\": " << ps.call_ms.size() << ",\n"
        << "  \"pub_call_p50_ms\": " << sip_ros2::percentile_nearest_rank(ps.call_ms, 0.50) << ",\n"
        << "  \"pub_call_p99_ms\": " << sip_ros2::percentile_nearest_rank(ps.call_ms, 0.99) << ",\n"
        << "  \"pub_call_max_ms\": " << call_max << "\n"
        << "}\n";
}

struct SubState {
    std::vector<SubRow> rows;
    std::set<uint32_t> seen;
    uint32_t dup_count = 0;
    uint32_t ooo_count = 0;
    uint32_t bad_tag = 0;
    uint32_t ptr_matches = 0;
    uint32_t stalls_injected = 0;
    bool have_prev_seq = false;
    uint32_t prev_seq = 0;
    std::atomic<bool> got_any{false};
    std::atomic<uint64_t> last_rx_mono_ns{0};
    bool stall_sched_init = false;
    uint64_t next_stall_ns = 0;
    double cpu_start = 0.0;
    uint64_t first_rx_ns = 0;
};

void write_sub_outputs(const std::string& json_path,
                       const std::string& csv_path,
                       const std::string& case_id,
                       const std::string& transport,
                       const std::string& reliability,
                       int depth,
                       int num_frames,
                       double max_age_ms,
                       double stall_ms,
                       double stall_interval_ms,
                       const SubState& ss,
                       double wall_sec,
                       double cpu_sec,
                       double cpu_pct) {
    std::vector<double> ages;
    ages.reserve(ss.rows.size());
    uint32_t expired = 0;
    double age_sum = 0.0;
    {
        std::ofstream cfs(csv_path);
        cfs << "seq,pub_ns,rx_ns,age_ms,expired,stalled_after,ptr_match\n";
        for (const auto& r : ss.rows) {
            ages.push_back(r.age_ms);
            age_sum += r.age_ms;
            if (r.expired) ++expired;
            cfs << r.seq << "," << r.pub_ns << "," << r.rx_ns << ","
                << std::fixed << std::setprecision(4) << r.age_ms << ","
                << (r.expired ? 1 : 0) << ","
                << (r.stalled_after ? 1 : 0) << ","
                << (r.ptr_match ? 1 : 0) << "\n";
        }
    }
    const uint32_t rx = static_cast<uint32_t>(ss.rows.size());
    const uint32_t fresh = (rx >= expired) ? (rx - expired) : 0U;
    const double arrival_rate = (num_frames > 0) ? (static_cast<double>(rx) / num_frames) : 0.0;
    const double expired_rate_rx = (rx > 0) ? (static_cast<double>(expired) / rx) : 0.0;
    const double fresh_rate_sent = (num_frames > 0) ? (static_cast<double>(fresh) / num_frames) : 0.0;
    const double age_mean = ages.empty() ? 0.0 : (age_sum / static_cast<double>(ages.size()));
    const double age_max = ages.empty() ? 0.0 : *std::max_element(ages.begin(), ages.end());
    const double zc_pct = (rx > 0) ? (100.0 * static_cast<double>(ss.ptr_matches) / rx) : 0.0;

    std::ofstream ofs(json_path);
    ofs << "{\n"
        << "  \"case_id\": \"" << sip_ros2::json_escape(case_id) << "\",\n"
        << "  \"transport\": \"" << sip_ros2::json_escape(transport) << "\",\n"
        << "  \"reliability\": \"" << sip_ros2::json_escape(reliability) << "\",\n"
        << "  \"depth\": " << depth << ",\n"
        << "  \"sent_expected\": " << num_frames << ",\n"
        << "  \"max_age_ms\": " << std::fixed << std::setprecision(2) << max_age_ms << ",\n"
        << "  \"stall_ms\": " << stall_ms << ",\n"
        << "  \"stall_interval_ms\": " << stall_interval_ms << ",\n"
        << "  \"stalls_injected\": " << ss.stalls_injected << ",\n"
        << "  \"wall_sec\": " << std::setprecision(4) << wall_sec << ",\n"
        << "  \"cpu_sec\": " << std::setprecision(4) << cpu_sec << ",\n"
        << "  \"cpu_pct\": " << std::setprecision(2) << cpu_pct << ",\n"
        << "  \"rx_frames\": " << rx << ",\n"
        << "  \"dropped_frames\": " << (num_frames >= static_cast<int>(rx) ? (num_frames - static_cast<int>(rx)) : 0) << ",\n"
        << "  \"dup_count\": " << ss.dup_count << ",\n"
        << "  \"ooo_count\": " << ss.ooo_count << ",\n"
        << "  \"bad_tag\": " << ss.bad_tag << ",\n"
        << "  \"arrival_rate\": " << std::setprecision(5) << arrival_rate << ",\n"
        << "  \"expired_count\": " << expired << ",\n"
        << "  \"expired_rate_of_rx\": " << std::setprecision(5) << expired_rate_rx << ",\n"
        << "  \"fresh_delivered\": " << fresh << ",\n"
        << "  \"effective_fresh_rate\": " << std::setprecision(5) << fresh_rate_sent << ",\n"
        << "  \"intra_ptr_matches\": " << ss.ptr_matches << ",\n"
        << "  \"intra_zero_copy_pct\": " << std::setprecision(2) << zc_pct << ",\n"
        << "  \"age_n\": " << ages.size() << ",\n"
        << "  \"age_mean_ms\": " << std::setprecision(4) << age_mean << ",\n"
        << "  \"age_p50_ms\": " << sip_ros2::percentile_nearest_rank(ages, 0.50) << ",\n"
        << "  \"age_p95_ms\": " << sip_ros2::percentile_nearest_rank(ages, 0.95) << ",\n"
        << "  \"age_p99_ms\": " << sip_ros2::percentile_nearest_rank(ages, 0.99) << ",\n"
        << "  \"age_max_ms\": " << age_max << "\n"
        << "}\n";
}

PubStats run_publisher_loop(rclcpp::Node::SharedPtr pub_node,
                            rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub,
                            const std::vector<std::vector<uint8_t>>& pool,
                            uint32_t w,
                            uint32_t h,
                            int num_frames,
                            double fps,
                            int wait_sub_timeout_ms) {
    // Wait until subscriber discovery completes so startup loss isn't conflated with QoS drops.
    const auto disc_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(wait_sub_timeout_ms);
    while (rclcpp::ok() && pub->get_subscription_count() < 1 &&
           std::chrono::steady_clock::now() < disc_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    PubStats ps;
    const uint64_t period_ns = static_cast<uint64_t>(std::llround(1e9 / fps));
    const double cpu0 = rusage_cpu_sec();
    const uint64_t t0_ns = mono_now_ns();
    uint64_t prev_pub_ns = 0;

    for (int i = 0; i < num_frames && rclcpp::ok(); ++i) {
        const uint64_t target_ns = t0_ns + static_cast<uint64_t>(i) * period_ns;
        while (rclcpp::ok()) {
            const uint64_t now = mono_now_ns();
            if (now >= target_ns) break;
            const uint64_t rem = target_ns - now;
            if (rem > 2000000ULL) {
                std::this_thread::sleep_for(std::chrono::nanoseconds(rem - 1000000ULL));
            } else {
                std::this_thread::yield();
            }
        }

        auto msg = std::make_unique<sensor_msgs::msg::Image>();
        msg->header.frame_id = sip_ros2::kFrameCamLeftOptical;
        msg->height = h;
        msg->width = w;
        msg->encoding = "bgr8";
        msg->is_bigendian = 0;
        msg->step = w * 3U;
        const auto& src = pool[static_cast<size_t>(i) % pool.size()];
        msg->data.resize(src.size());
        std::memcpy(msg->data.data(), src.data(), src.size());

        const uint64_t raw_ptr = reinterpret_cast<uint64_t>(msg.get());
        write_header_tag(msg->data.data(), static_cast<uint32_t>(i), raw_ptr);

        const uint64_t pub_ns = mono_now_ns();
        msg->header.stamp = sip_ros2::mono_ns_to_ros_stamp(pub_ns, 0);
        if (prev_pub_ns > 0) {
            ps.period_ms.push_back(static_cast<double>(pub_ns - prev_pub_ns) / 1e6);
        }
        prev_pub_ns = pub_ns;

        const uint64_t c0 = mono_now_ns();
        pub->publish(std::move(msg));
        const uint64_t c1 = mono_now_ns();
        ps.call_ms.push_back(static_cast<double>(c1 - c0) / 1e6);
        ++ps.sent;
    }
    const uint64_t end_ns = mono_now_ns();
    ps.wall_sec = static_cast<double>(end_ns - t0_ns) / 1e9;
    ps.cpu_sec = rusage_cpu_sec() - cpu0;
    ps.cpu_pct = (ps.wall_sec > 0.0) ? (100.0 * ps.cpu_sec / ps.wall_sec) : 0.0;
    RCLCPP_INFO(pub_node->get_logger(),
                "Pub done: sent=%u wall=%.3fs cpu=%.2f%% call_p99=%.3fms period_p99=%.3fms",
                ps.sent, ps.wall_sec, ps.cpu_pct,
                sip_ros2::percentile_nearest_rank(ps.call_ms, 0.99),
                sip_ros2::percentile_nearest_rank(ps.period_ms, 0.99));
    return ps;
}

void on_image_cb(sensor_msgs::msg::Image::UniquePtr msg,
                 SubState& ss,
                 double max_age_ms,
                 double stall_ms,
                 double stall_interval_ms) {
    const uint64_t rx_ns = mono_now_ns();
    if (!ss.got_any.exchange(true)) {
        ss.first_rx_ns = rx_ns;
        ss.next_stall_ns = rx_ns + static_cast<uint64_t>(std::llround(stall_interval_ms * 1e6));
        ss.stall_sched_init = true;
    }
    ss.last_rx_mono_ns.store(rx_ns);

    uint32_t seq = 0;
    uint64_t pub_ptr = 0;
    const bool ok = read_header_tag(msg->data, seq, pub_ptr);
    if (!ok) {
        ++ss.bad_tag;
        return;
    }
    const uint64_t sub_ptr = reinterpret_cast<uint64_t>(msg.get());
    const bool ptr_match = (sub_ptr == pub_ptr);
    if (ptr_match) ++ss.ptr_matches;

    if (ss.seen.find(seq) != ss.seen.end()) ++ss.dup_count;
    else ss.seen.insert(seq);
    if (ss.have_prev_seq && seq <= ss.prev_seq) ++ss.ooo_count;
    ss.have_prev_seq = true;
    ss.prev_seq = seq;

    const uint64_t pub_ns = static_cast<uint64_t>(sip_ros2::stamp_to_total_ns(msg->header.stamp));
    const double age_ms = static_cast<double>(static_cast<int64_t>(rx_ns) - static_cast<int64_t>(pub_ns)) / 1e6;
    const bool expired = (age_ms > max_age_ms);

    bool stalled = false;
    if (stall_ms > 0.0 && stall_interval_ms > 0.0 && ss.stall_sched_init && rx_ns >= ss.next_stall_ns) {
        stalled = true;
        ++ss.stalls_injected;
        // Advance wall-clock stall schedule uniformly across all QoS modes.
        while (ss.next_stall_ns <= rx_ns) {
            ss.next_stall_ns += static_cast<uint64_t>(std::llround(stall_interval_ms * 1e6));
        }
    }

    ss.rows.push_back({seq, pub_ns, rx_ns, age_ms, expired, stalled, ptr_match});

    if (stalled) {
        std::this_thread::sleep_for(std::chrono::microseconds(
            static_cast<int64_t>(std::llround(stall_ms * 1000.0))));
        ss.last_rx_mono_ns.store(mono_now_ns());
    }
}

}  // namespace

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions cfg_opts;
    auto cfg = std::make_shared<rclcpp::Node>("w17_cfg_holder", cfg_opts);
    const std::string role = cfg->declare_parameter<std::string>("role", "intra");
    const std::string case_id = cfg->declare_parameter<std::string>("case_id", "default");
    const std::string reliability = cfg->declare_parameter<std::string>("reliability", "best_effort");
    const int depth = cfg->declare_parameter<int>("depth", 1);
    const int num_frames = cfg->declare_parameter<int>("num_frames", 200);
    const double fps = cfg->declare_parameter<double>("fps", 25.0);
    const double max_age_ms = cfg->declare_parameter<double>("max_age_ms", 120.0);
    const double stall_ms = cfg->declare_parameter<double>("stall_ms", 0.0);
    const double stall_interval_ms = cfg->declare_parameter<double>("stall_interval_ms", 600.0);
    const double idle_timeout_sec = cfg->declare_parameter<double>("idle_timeout_sec", 2.0);
    const double startup_timeout_sec = cfg->declare_parameter<double>("startup_timeout_sec", 20.0);
    const std::string pack_path = cfg->declare_parameter<std::string>("pack_path", "");
    const std::string out_dir = cfg->declare_parameter<std::string>("out_dir", ".");
    cfg.reset();

    const auto qos = make_w17_qos(reliability, static_cast<size_t>(std::max(1, depth)));

    if (role == "pub") {
        uint32_t w = 640, h = 480;
        auto pool = load_bgr_pool(pack_path, w, h, 32);
        auto pub_node = std::make_shared<rclcpp::Node>("w17_ipc_pub");
        auto pub = pub_node->create_publisher<sensor_msgs::msg::Image>(kTopicW17Image, qos);
        auto ps = run_publisher_loop(pub_node, pub, pool, w, h, num_frames, fps, 15000);
        write_pub_json(out_dir + "/pub_summary.json", case_id, "ipc", reliability, depth, fps, ps);
        // Short tail so Reliable ACKs flush before writer destroys endpoint.
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        rclcpp::shutdown();
        return 0;
    }

    if (role == "sub") {
        auto sub_node = std::make_shared<rclcpp::Node>("w17_ipc_sub");
        SubState ss;
        ss.cpu_start = rusage_cpu_sec();
        const uint64_t t_start = mono_now_ns();
        auto sub = sub_node->create_subscription<sensor_msgs::msg::Image>(
            kTopicW17Image, qos,
            [&](sensor_msgs::msg::Image::UniquePtr msg) {
                on_image_cb(std::move(msg), ss, max_age_ms, stall_ms, stall_interval_ms);
            });
        while (rclcpp::ok()) {
            rclcpp::spin_some(sub_node);
            const uint64_t now = mono_now_ns();
            if (ss.got_any.load()) {
                const double idle_s = static_cast<double>(now - ss.last_rx_mono_ns.load()) / 1e9;
                if (idle_s >= idle_timeout_sec) break;
            } else {
                const double wait_s = static_cast<double>(now - t_start) / 1e9;
                if (wait_s >= startup_timeout_sec) break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        const uint64_t t_end = ss.got_any.load() ? ss.last_rx_mono_ns.load() : mono_now_ns();
        const double active_wall = ss.got_any.load()
            ? std::max(0.001, static_cast<double>(t_end - ss.first_rx_ns) / 1e9)
            : static_cast<double>(t_end - t_start) / 1e9;
        const double cpu_sec = rusage_cpu_sec() - ss.cpu_start;
        const double cpu_pct = 100.0 * cpu_sec / active_wall;
        write_sub_outputs(out_dir + "/sub_summary.json", out_dir + "/sub_frames.csv",
                          case_id, "ipc", reliability, depth, num_frames, max_age_ms,
                          stall_ms, stall_interval_ms, ss, active_wall, cpu_sec, cpu_pct);
        RCLCPP_INFO(sub_node->get_logger(),
                    "Sub done [%s]: rx=%zu/%d stalls=%u cpu=%.2f%%",
                    case_id.c_str(), ss.rows.size(), num_frames, ss.stalls_injected, cpu_pct);
        rclcpp::shutdown();
        return ss.rows.empty() ? 1 : 0;
    }

    if (role == "intra") {
        uint32_t w = 640, h = 480;
        auto pool = load_bgr_pool(pack_path, w, h, 32);

        rclcpp::NodeOptions intra_opts;
        intra_opts.use_intra_process_comms(true);
        auto pub_node = std::make_shared<rclcpp::Node>("w17_intra_pub", intra_opts);
        auto sub_node = std::make_shared<rclcpp::Node>("w17_intra_sub", intra_opts);

        SubState ss;
        const double proc_cpu0 = rusage_cpu_sec();
        auto pub = pub_node->create_publisher<sensor_msgs::msg::Image>(kTopicW17Image, qos);
        auto sub = sub_node->create_subscription<sensor_msgs::msg::Image>(
            kTopicW17Image, qos,
            [&](sensor_msgs::msg::Image::UniquePtr msg) {
                on_image_cb(std::move(msg), ss, max_age_ms, stall_ms, stall_interval_ms);
            });

        // Dedicated subscriber thread so periodic subscriber stalls NEVER freeze publisher pacing.
        std::atomic<bool> stop_sub{false};
        std::thread sub_thread([&]() {
            rclcpp::executors::SingleThreadedExecutor sub_exec;
            sub_exec.add_node(sub_node);
            while (rclcpp::ok() && !stop_sub.load()) {
                sub_exec.spin_some(std::chrono::milliseconds(2));
                std::this_thread::sleep_for(std::chrono::microseconds(500));
            }
            sub_exec.remove_node(sub_node);
        });

        auto ps = run_publisher_loop(pub_node, pub, pool, w, h, num_frames, fps, 5000);
        // Wait for queued messages to drain after last publish.
        const uint64_t drain_start = mono_now_ns();
        while (rclcpp::ok()) {
            const uint64_t now = mono_now_ns();
            const double idle_s = ss.got_any.load()
                ? (static_cast<double>(now - ss.last_rx_mono_ns.load()) / 1e9)
                : (static_cast<double>(now - drain_start) / 1e9);
            if (idle_s >= idle_timeout_sec) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        stop_sub.store(true);
        sub_thread.join();

        const double proc_cpu_sec = rusage_cpu_sec() - proc_cpu0;
        const double proc_wall = std::max(0.001, ps.wall_sec);
        const double total_cpu_pct = 100.0 * proc_cpu_sec / proc_wall;
        // Record combined single-process CPU on sub_summary; pub_summary uses same wall window.
        ps.cpu_sec = 0.0;
        ps.cpu_pct = 0.0;
        write_pub_json(out_dir + "/pub_summary.json", case_id, "intra", reliability, depth, fps, ps);
        write_sub_outputs(out_dir + "/sub_summary.json", out_dir + "/sub_frames.csv",
                          case_id, "intra", reliability, depth, num_frames, max_age_ms,
                          stall_ms, stall_interval_ms, ss, proc_wall, proc_cpu_sec, total_cpu_pct);
        RCLCPP_INFO(sub_node->get_logger(),
                    "Intra done [%s]: rx=%zu/%d ptr_match=%u stalls=%u total_cpu=%.2f%%",
                    case_id.c_str(), ss.rows.size(), num_frames, ss.ptr_matches,
                    ss.stalls_injected, total_cpu_pct);
        rclcpp::shutdown();
        return ss.rows.empty() ? 1 : 0;
    }

    RCLCPP_ERROR(rclcpp::get_logger("w17"), "Unknown role: %s (expected pub|sub|intra)", role.c_str());
    rclcpp::shutdown();
    return 2;
}
