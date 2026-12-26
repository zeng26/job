#include "v4l2_buffer_manager.hpp"
#include "w01_frame_types.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <climits>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <linux/videodev2.h>
#include <mutex>
#include <sstream>
#include <string>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

volatile sig_atomic_t g_signal_num = 0;

void handle_signal(int sig) {
    g_signal_num = sig;
}

uint64_t now_mono_ns() {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

void sleep_ms(uint32_t ms) {
    if (ms == 0) return;
    struct timespec req;
    req.tv_sec = static_cast<time_t>(ms / 1000U);
    req.tv_nsec = static_cast<long>(ms % 1000U) * 1000000L;
    while (nanosleep(&req, &req) == -1 && errno == EINTR && g_signal_num == 0) {
    }
}

void sleep_ns(uint64_t ns) {
    if (ns == 0) return;
    struct timespec req;
    req.tv_sec = static_cast<time_t>(ns / 1000000000ULL);
    req.tv_nsec = static_cast<long>(ns % 1000000000ULL);
    while (nanosleep(&req, &req) == -1 && errno == EINTR && g_signal_num == 0) {
    }
}

std::string json_escape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (size_t i = 0; i < s.size(); ++i) {
        unsigned char c = static_cast<unsigned char>(s[i]);
        switch (c) {
            case '\"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
        }
    }
    return out;
}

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

struct ProcStatus {
    long vm_rss_kb = -1;
    long vm_hwm_kb = -1;
    int fd_count = -1;
};

long parse_kb_line(const std::string& line) {
    std::istringstream iss(line);
    std::string key;
    long val = -1;
    iss >> key >> val;
    return val;
}

ProcStatus read_proc_status() {
    ProcStatus st;
    std::ifstream ifs("/proc/self/status");
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.compare(0, 6, "VmRSS:") == 0) st.vm_rss_kb = parse_kb_line(line);
        else if (line.compare(0, 6, "VmHWM:") == 0) st.vm_hwm_kb = parse_kb_line(line);
    }
    DIR* d = opendir("/proc/self/fd");
    if (d != NULL) {
        int n = 0;
        while (struct dirent* de = readdir(d)) {
            if (de->d_name[0] != '.') ++n;
        }
        closedir(d);
        st.fd_count = n;
    }
    return st;
}

double timeval_to_sec(const struct timeval& tv) {
    return static_cast<double>(tv.tv_sec) + static_cast<double>(tv.tv_usec) / 1e6;
}

std::string resolve_path(const std::string& p) {
    char buf[PATH_MAX];
    if (::realpath(p.c_str(), buf) != NULL) {
        return std::string(buf);
    }
    return p;
}

// ---------------------------------------------------------------------------
// Stable device discovery (--list-devices)
// ---------------------------------------------------------------------------
bool query_capture_node(const std::string& dev_path, std::string& driver,
                        std::string& card, std::string& bus_info, bool& is_capture) {
    is_capture = false;
    int fd = ::open(dev_path.c_str(), O_RDWR | O_NONBLOCK, 0);
    if (fd < 0) return false;
    struct v4l2_capability cap;
    std::memset(&cap, 0, sizeof(cap));
    int r = ::ioctl(fd, VIDIOC_QUERYCAP, &cap);
    ::close(fd);
    if (r < 0) return false;
    uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS)
                        ? cap.device_caps
                        : cap.capabilities;
    is_capture = ((caps & V4L2_CAP_VIDEO_CAPTURE) != 0U) &&
                 ((caps & V4L2_CAP_STREAMING) != 0U);
    driver = reinterpret_cast<const char*>(cap.driver);
    card = reinterpret_cast<const char*>(cap.card);
    bus_info = reinterpret_cast<const char*>(cap.bus_info);
    return true;
}

int list_stable_devices() {
    std::vector<std::string> dirs;
    dirs.push_back("/dev/v4l/by-id");
    dirs.push_back("/dev/v4l/by-path");
    std::cout << "{\n  \"devices\": [\n";
    bool first = true;
    for (size_t di = 0; di < dirs.size(); ++di) {
        DIR* d = opendir(dirs[di].c_str());
        if (d == NULL) continue;
        std::vector<std::string> names;
        while (struct dirent* de = readdir(d)) {
            if (de->d_name[0] != '.') names.push_back(de->d_name);
        }
        closedir(d);
        std::sort(names.begin(), names.end());
        for (size_t ni = 0; ni < names.size(); ++ni) {
            std::string full = dirs[di] + "/" + names[ni];
            std::string real = resolve_path(full);
            std::string drv, card, bus;
            bool is_cap = false;
            if (!query_capture_node(real, drv, card, bus, is_cap)) continue;
            if (!first) std::cout << ",\n";
            first = false;
            std::cout << "    {\"stable_path\": \"" << json_escape(full)
                      << "\", \"resolved\": \"" << json_escape(real)
                      << "\", \"is_capture\": " << (is_cap ? "true" : "false")
                      << ", \"driver\": \"" << json_escape(drv)
                      << "\", \"card\": \"" << json_escape(card)
                      << "\", \"bus_info\": \"" << json_escape(bus) << "\"}";
        }
    }
    std::cout << "\n  ]\n}\n";
    return 0;
}

// ---------------------------------------------------------------------------
// Shared async CSV writer (source-tagged rows for left/right streams)
// ---------------------------------------------------------------------------
struct TaggedRecord {
    uint8_t source_idx; // 0 = left, 1 = right
    sip::FrameRecord rec;
};

class SharedCsvWriter {
public:
    SharedCsvWriter(const std::string& run_id, const std::string& s0,
                    const std::string& s1, size_t cap)
        : run_id_(run_id),
          ring_(cap),
          head_(0),
          tail_(0),
          count_(0),
          stop_(false),
          io_error_(false),
          rows_written_(0),
          dropped_(0) {
        sources_[0] = s0;
        sources_[1] = s1;
    }

    ~SharedCsvWriter() { stop_and_close(); }

    bool open(const std::string& path) {
        if (path.empty()) return false;
        ofs_.open(path.c_str(), std::ios::out | std::ios::trunc | std::ios::binary);
        if (!ofs_.is_open()) {
            std::cerr << "[CSV FATAL] cannot open " << path << "\n";
            return false;
        }
        static const char* kHeader =
            "run_id,source,generation,sequence,trigger_id,clock_id,stamp_kind,"
            "driver_ns,dq_ns,paired_id,queue_depth,infer_end_ns,publish_ns,"
            "drop_reason,buf_index,buf_length,bytes_used,v4l2_flags_hex,"
            "seq_delta,seq_reset,marker_ok,consumer_delay_ms\n";
        ofs_.write(kHeader, static_cast<std::streamsize>(std::strlen(kHeader)));
        if (!ofs_.good()) {
            io_error_ = true;
            return false;
        }
        worker_ = std::thread(&SharedCsvWriter::run, this);
        return true;
    }

    bool push(uint8_t source_idx, const sip::FrameRecord& rec) {
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (count_ >= ring_.size()) {
                ++dropped_;
                return false;
            }
            ring_[tail_].source_idx = source_idx;
            ring_[tail_].rec = rec;
            tail_ = (tail_ + 1) % ring_.size();
            ++count_;
        }
        cv_.notify_one();
        return true;
    }

    void stop_and_close() {
        if (worker_.joinable()) {
            {
                std::lock_guard<std::mutex> lk(mu_);
                stop_ = true;
            }
            cv_.notify_all();
            worker_.join();
        }
        if (ofs_.is_open()) {
            ofs_.flush();
            if (!ofs_.good()) io_error_ = true;
            ofs_.close();
        }
    }

    uint64_t rows_written() const { return rows_written_.load(); }
    uint64_t dropped() const { return dropped_.load(); }
    bool io_error() const { return io_error_.load(); }

private:
    void run() {
        std::vector<TaggedRecord> batch;
        batch.reserve(1024);
        std::string chunk;
        chunk.reserve(131072);
        uint64_t last_flush_ns = now_mono_ns();

        for (;;) {
            batch.clear();
            {
                std::unique_lock<std::mutex> lk(mu_);
                cv_.wait(lk, [this]() { return count_ > 0 || stop_; });
                size_t take = std::min(count_, static_cast<size_t>(1024));
                for (size_t i = 0; i < take; ++i) {
                    batch.push_back(ring_[head_]);
                    head_ = (head_ + 1) % ring_.size();
                }
                count_ -= take;
                if (take == 0 && stop_) break;
            }
            if (!batch.empty()) {
                chunk.clear();
                char line[416];
                for (size_t i = 0; i < batch.size(); ++i) {
                    const sip::FrameRecord& r = batch[i].rec;
                    const std::string& src = sources_[batch[i].source_idx & 1U];
                    char pub_buf[32];
                    if (r.publish_ns > 0) {
                        std::snprintf(pub_buf, sizeof(pub_buf), "%llu",
                                      static_cast<unsigned long long>(r.publish_ns));
                    } else {
                        pub_buf[0] = '\0';
                    }
                    int n = std::snprintf(
                        line, sizeof(line),
                        "%s,%s,%u,%u,,%s,%s,%llu,%llu,,%u,,%s,%s,%u,%u,%u,0x%x,%u,%u,%u,%u\n",
                        run_id_.c_str(),
                        src.c_str(),
                        r.generation,
                        r.sequence,
                        sip::clock_id_from_v4l2_flags(r.v4l2_flags),
                        sip::stamp_kind_from_v4l2_flags(r.v4l2_flags),
                        static_cast<unsigned long long>(r.driver_ns),
                        static_cast<unsigned long long>(r.dq_ns),
                        r.queue_depth,
                        pub_buf,
                        sip::drop_reason_str(static_cast<sip::DropReason>(r.drop_reason)),
                        r.buf_index,
                        r.buf_length,
                        r.bytes_used,
                        r.v4l2_flags,
                        r.seq_delta,
                        static_cast<unsigned int>(r.seq_reset),
                        static_cast<unsigned int>(r.marker_ok),
                        r.consumer_delay_ms);
                    if (n > 0) {
                        chunk.append(line, static_cast<size_t>(
                                               std::min(n, static_cast<int>(sizeof(line) - 1))));
                    }
                }
                ofs_.write(chunk.data(), static_cast<std::streamsize>(chunk.size()));
                if (!ofs_.good()) io_error_ = true;
                else rows_written_.fetch_add(static_cast<uint64_t>(batch.size()));
            }
            uint64_t now = now_mono_ns();
            if (now - last_flush_ns >= 1000000000ULL) {
                ofs_.flush();
                if (!ofs_.good()) io_error_ = true;
                last_flush_ns = now;
            }
        }
    }

    std::string run_id_;
    std::string sources_[2];
    std::ofstream ofs_;
    std::vector<TaggedRecord> ring_;
    size_t head_;
    size_t tail_;
    size_t count_;
    std::mutex mu_;
    std::condition_variable cv_;
    std::thread worker_;
    bool stop_;
    std::atomic<bool> io_error_;
    std::atomic<uint64_t> rows_written_;
    std::atomic<uint64_t> dropped_;
};

// ---------------------------------------------------------------------------
// Per-stream independent bounded DropOldest queue
// ---------------------------------------------------------------------------
struct FrameSlot {
    sip::FrameRecord rec;
    std::vector<uint8_t> payload;
    uint32_t payload_len;
    FrameSlot() : payload_len(0) { std::memset(&rec, 0, sizeof(rec)); }
};

class IndependentQueue {
public:
    IndependentQueue(size_t capacity, size_t slot_bytes)
        : slots_(capacity),
          head_(0),
          tail_(0),
          count_(0),
          slot_bytes_(slot_bytes),
          stop_(false),
          max_depth_(0) {
        for (size_t i = 0; i < slots_.size(); ++i) {
            slots_[i].payload.resize(slot_bytes_);
        }
    }

    bool push_drop_oldest(sip::FrameRecord& rec, const uint8_t* src, uint32_t len,
                          sip::FrameRecord& evicted_out) {
        bool evicted = false;
        std::lock_guard<std::mutex> lk(mu_);
        if (count_ == slots_.size()) {
            evicted = true;
            evicted_out = slots_[head_].rec;
            evicted_out.publish_ns = 0;
            evicted_out.drop_reason = static_cast<uint8_t>(sip::DropReason::QUEUE_DROP_OLDEST);
            head_ = (head_ + 1) % slots_.size();
            --count_;
        }
        FrameSlot& dst = slots_[tail_];
        uint32_t copy_len = 0;
        if (src != NULL && len > 0) {
            if (len <= slot_bytes_) {
                std::memcpy(dst.payload.data(), src, len);
                copy_len = len;
            } else {
                rec.drop_reason = static_cast<uint8_t>(sip::DropReason::PAYLOAD_POOL_TOO_SMALL);
            }
        }
        rec.queue_depth = static_cast<uint32_t>(count_ + 1);
        dst.rec = rec;
        dst.payload_len = copy_len;
        tail_ = (tail_ + 1) % slots_.size();
        ++count_;
        if (count_ > max_depth_) max_depth_ = count_;
        cv_.notify_one();
        return evicted;
    }

    bool pop_wait(sip::FrameRecord& rec_out, uint32_t& len_out) {
        std::unique_lock<std::mutex> lk(mu_);
        cv_.wait(lk, [this]() { return count_ > 0 || stop_; });
        if (count_ == 0) return false;
        rec_out = slots_[head_].rec;
        len_out = slots_[head_].payload_len;
        head_ = (head_ + 1) % slots_.size();
        --count_;
        return true;
    }

    void request_stop() {
        std::lock_guard<std::mutex> lk(mu_);
        stop_ = true;
        cv_.notify_all();
    }

    size_t max_depth() const {
        std::lock_guard<std::mutex> lk(mu_);
        return max_depth_;
    }

private:
    std::vector<FrameSlot> slots_;
    size_t head_;
    size_t tail_;
    size_t count_;
    size_t slot_bytes_;
    bool stop_;
    size_t max_depth_;
    mutable std::mutex mu_;
    std::condition_variable cv_;
};

// ---------------------------------------------------------------------------
// Stream configuration & runtime telemetry
// ---------------------------------------------------------------------------
enum class SourceKind {
    NONE,
    V4L2,
    PACK
};

struct StreamConfig {
    std::string label;
    uint8_t source_idx = 0;
    std::string raw_spec;
    SourceKind kind = SourceKind::NONE;
    std::string path;
    std::string resolved_path;
    uint32_t width = 640;
    uint32_t height = 480;
    uint32_t fps = 25;
    uint32_t bufs = 4;
    uint32_t queue_cap = 8;
    uint32_t consumer_delay_ms = 0;
    uint32_t inline_delay_ms = 0;
    uint32_t max_timeouts = 6;
    uint32_t min_frames = 10;
    uint32_t max_slot_bytes = 2U * 1024U * 1024U;
    double duration_s = 10.0;
    bool loop_pack = true;
};

struct StreamStats {
    std::string driver;
    std::string card;
    std::string bus_info;
    std::string act_fmt;
    uint32_t act_width = 0;
    uint32_t act_height = 0;
    uint64_t raw_dequeued = 0;
    uint64_t consumed = 0;
    uint64_t queue_drop_oldest = 0;
    uint64_t shutdown_unconsumed = 0;
    uint64_t total_bytes = 0;
    uint64_t driver_seq_missing = 0;
    uint64_t driver_seq_resets = 0;
    uint32_t max_seq_jump = 1;
    uint64_t queue_max_depth = 0;
    uint64_t v4l2_error_flags = 0;
    uint64_t bytes_overflow = 0;
    uint64_t bad_soi = 0;
    uint64_t bad_eoi = 0;
    uint64_t multi_frame = 0;
    uint64_t crc_bad = 0;
    uint64_t poll_timeouts = 0;
    uint64_t wall_ns = 0;
    int exit_code = 0;
    std::string exit_reason = "completed";
};

bool parse_stream_spec(const std::string& raw, SourceKind& kind, std::string& path) {
    if (raw.empty() || raw == "none") {
        kind = SourceKind::NONE;
        path.clear();
        return true;
    }
    if (raw.compare(0, 5, "v4l2:") == 0) {
        kind = SourceKind::V4L2;
        path = raw.substr(5);
        return !path.empty();
    }
    if (raw.compare(0, 5, "pack:") == 0) {
        kind = SourceKind::PACK;
        path = raw.substr(5);
        return !path.empty();
    }
    if (raw.compare(0, 5, "/dev/") == 0) {
        kind = SourceKind::V4L2;
        path = raw;
        return true;
    }
    return false;
}

void validate_mjpg_bytes(const uint8_t* ptr, uint32_t len, uint32_t buf_len, uint32_t flags,
                         uint8_t& marker_ok, sip::DropReason& reason,
                         StreamStats& st) {
    if ((flags & V4L2_BUF_FLAG_ERROR) != 0U) {
        marker_ok = 0;
        reason = sip::DropReason::V4L2_ERROR_FLAG;
        ++st.v4l2_error_flags;
        return;
    }
    if (len > buf_len) {
        marker_ok = 0;
        reason = sip::DropReason::BYTES_OVERFLOW;
        ++st.bytes_overflow;
        return;
    }
    if (ptr == NULL || len < 4U || ptr[0] != 0xFFU || ptr[1] != 0xD8U) {
        marker_ok = 0;
        reason = sip::DropReason::BAD_JPEG_SOI;
        ++st.bad_soi;
        return;
    }
    size_t tail = len;
    while (tail >= 2U && ptr[tail - 1] == 0x00U) --tail;
    if (tail < 2U || ptr[tail - 2] != 0xFFU || ptr[tail - 1] != 0xD9U) {
        marker_ok = 0;
        reason = sip::DropReason::BAD_JPEG_EOI;
        ++st.bad_eoi;
        return;
    }
    // Count internal SOI/EOI occurrences to expose concatenated multi-frame buffers.
    uint32_t n_soi = 0, n_eoi = 0;
    for (size_t i = 0; i + 1 < tail; ++i) {
        if (ptr[i] == 0xFFU) {
            if (ptr[i + 1] == 0xD8U) ++n_soi;
            else if (ptr[i + 1] == 0xD9U) ++n_eoi;
        }
    }
    if (n_soi > 1 || n_eoi > 1) {
        ++st.multi_frame;
    }
    marker_ok = 1;
    reason = sip::DropReason::NONE;
}

void run_v4l2_stream(const StreamConfig& cfg, SharedCsvWriter& csv, StreamStats& st) {
    sip::RealV4l2Ops ops;
    sip::BufferManager mgr(&ops);
    if (!mgr.open(cfg.resolved_path) ||
        !mgr.set_format(cfg.width, cfg.height, V4L2_PIX_FMT_MJPEG) ||
        !mgr.request_buffers(cfg.bufs)) {
        st.exit_code = 1;
        st.exit_reason = "v4l2_init_failed";
        return;
    }
    {
        std::string drv, card, bus;
        bool is_cap = false;
        query_capture_node(cfg.resolved_path, drv, card, bus, is_cap);
        st.driver = drv;
        st.card = card;
        st.bus_info = bus;
    }
    st.act_fmt = sip::fourcc_to_string(mgr.pixfmt());
    st.act_width = mgr.width();
    st.act_height = mgr.height();

    IndependentQueue queue(cfg.queue_cap, cfg.max_slot_bytes);
    std::atomic<uint64_t> consumed(0);
    std::thread consumer([&]() {
        sip::FrameRecord rec;
        uint32_t len = 0;
        while (queue.pop_wait(rec, len)) {
            (void)len;
            if (cfg.consumer_delay_ms > 0) sleep_ms(cfg.consumer_delay_ms);
            rec.publish_ns = now_mono_ns();
            csv.push(cfg.source_idx, rec);
            consumed.fetch_add(1);
        }
    });

    if (!mgr.start_streaming()) {
        queue.request_stop();
        consumer.join();
        st.exit_code = 1;
        st.exit_reason = "streamon_failed";
        return;
    }

    uint64_t t_start = now_mono_ns();
    uint64_t t_end = t_start + static_cast<uint64_t>(cfg.duration_s * 1e9);
    uint32_t consec_to = 0;
    uint32_t last_seq = 0;
    bool have_seq = false;

    while (g_signal_num == 0) {
        uint64_t now = now_mono_ns();
        if (now >= t_end) break;
        int remain_ms = static_cast<int>(std::max<uint64_t>(1ULL, (t_end - now) / 1000000ULL));
        int to_ms = std::min(1200, std::max(1, remain_ms + 100));
        if (st.raw_dequeued == 0) to_ms = std::min(3000, std::max(to_ms, 2000));

        sip::FrameLease lease;
        sip::LeaseStatus ls = mgr.dequeue_lease(to_ms, lease);
        if (ls == sip::LeaseStatus::AGAIN) continue;
        if (ls == sip::LeaseStatus::TIMEOUT) {
            ++st.poll_timeouts;
            ++consec_to;
            if (consec_to >= cfg.max_timeouts) {
                st.exit_code = 3;
                st.exit_reason = "poll_timeout_fatal";
                break;
            }
            continue;
        }
        if (ls == sip::LeaseStatus::BYTES_OVERFLOW) {
            ++st.bytes_overflow;
            continue;
        }
        if (ls != sip::LeaseStatus::OK) {
            st.exit_code = 4;
            st.exit_reason = "dequeue_fatal";
            break;
        }
        consec_to = 0;

        const sip::FrameMeta& m = lease.meta();
        uint32_t seq_delta = 1;
        uint8_t seq_reset = 0;
        if (have_seq) {
            if (m.sequence <= last_seq) {
                seq_reset = 1;
                ++st.driver_seq_resets;
            } else {
                seq_delta = m.sequence - last_seq;
                if (seq_delta > 1) {
                    st.driver_seq_missing += static_cast<uint64_t>(seq_delta - 1);
                    if (seq_delta > st.max_seq_jump) st.max_seq_jump = seq_delta;
                }
            }
        } else {
            have_seq = true;
        }
        last_seq = m.sequence;

        uint8_t marker_ok = 1;
        sip::DropReason reason = sip::DropReason::NONE;
        validate_mjpg_bytes(lease.data(), m.bytes_used, m.buf_length, m.v4l2_flags,
                            marker_ok, reason, st);

        sip::FrameRecord rec;
        std::memset(&rec, 0, sizeof(rec));
        rec.generation = m.generation;
        rec.sequence = m.sequence;
        rec.buf_index = m.index;
        rec.buf_length = m.buf_length;
        rec.bytes_used = m.bytes_used;
        rec.v4l2_flags = m.v4l2_flags;
        rec.seq_delta = seq_delta;
        rec.seq_reset = seq_reset;
        rec.driver_ns = m.driver_ns;
        rec.dq_ns = m.dq_ns;
        rec.marker_ok = marker_ok;
        rec.drop_reason = static_cast<uint8_t>(reason);
        rec.consumer_delay_ms = cfg.consumer_delay_ms;

        ++st.raw_dequeued;
        st.total_bytes += m.bytes_used;

        sip::FrameRecord evicted;
        if (queue.push_drop_oldest(rec, lease.data(), m.bytes_used, evicted)) {
            csv.push(cfg.source_idx, evicted);
            ++st.queue_drop_oldest;
        }

        if (cfg.inline_delay_ms > 0) sleep_ms(cfg.inline_delay_ms);
        // FrameLease destructor releases refcount -> VIDIOC_QBUF once!
    }

    st.wall_ns = now_mono_ns() - t_start;
    mgr.stop_streaming();
    mgr.close();

    queue.request_stop();
    consumer.join();

    st.consumed = consumed.load();
    st.queue_max_depth = queue.max_depth();
    if (st.exit_code == 0 && st.raw_dequeued < cfg.min_frames) {
        st.exit_code = 5;
        st.exit_reason = "below_min_frames";
    }
}

void run_pack_replay_stream(const StreamConfig& cfg, SharedCsvWriter& csv, StreamStats& st) {
    std::ifstream ifs(cfg.path.c_str(), std::ios::in | std::ios::binary);
    if (!ifs.is_open()) {
        st.exit_code = 1;
        st.exit_reason = "pack_open_failed";
        return;
    }
    uint8_t fh[sip::kPackFileHeaderBytes];
    ifs.read(reinterpret_cast<char*>(fh), static_cast<std::streamsize>(sizeof(fh)));
    if (ifs.gcount() != static_cast<std::streamsize>(sizeof(fh)) ||
        std::memcmp(fh, "MJPGPK01", 8) != 0) {
        st.exit_code = 1;
        st.exit_reason = "pack_bad_header";
        return;
    }
    st.driver = "pack_replay";
    st.card = cfg.path;
    st.bus_info = "file";
    st.act_width = get_u32_le(fh + 12);
    st.act_height = get_u32_le(fh + 16);
    st.act_fmt = sip::fourcc_to_string(get_u32_le(fh + 20));

    IndependentQueue queue(cfg.queue_cap, cfg.max_slot_bytes);
    std::atomic<uint64_t> consumed(0);
    std::thread consumer([&]() {
        sip::FrameRecord rec;
        uint32_t len = 0;
        while (queue.pop_wait(rec, len)) {
            (void)len;
            if (cfg.consumer_delay_ms > 0) sleep_ms(cfg.consumer_delay_ms);
            rec.publish_ns = now_mono_ns();
            csv.push(cfg.source_idx, rec);
            consumed.fetch_add(1);
        }
    });

    uint64_t period_ns = (cfg.fps > 0) ? (1000000000ULL / cfg.fps) : 33333333ULL;
    uint64_t t_start = now_mono_ns();
    uint64_t t_end = t_start + static_cast<uint64_t>(cfg.duration_s * 1e9);
    uint64_t next_tick = t_start;
    uint32_t gen = 1;
    uint32_t synth_seq = 0;
    std::vector<uint8_t> payload;

    while (g_signal_num == 0) {
        uint64_t now = now_mono_ns();
        if (now >= t_end) break;

        uint8_t rh[sip::kPackRecHeaderBytes];
        ifs.read(reinterpret_cast<char*>(rh), static_cast<std::streamsize>(sizeof(rh)));
        if (ifs.gcount() == 0) {
            if (!cfg.loop_pack) break;
            ifs.clear();
            ifs.seekg(static_cast<std::streamoff>(sip::kPackFileHeaderBytes), std::ios::beg);
            ++gen;
            synth_seq = 0;
            continue;
        }
        if (ifs.gcount() != static_cast<std::streamsize>(sizeof(rh)) ||
            std::memcmp(rh, "FRM1", 4) != 0) {
            st.exit_code = 4;
            st.exit_reason = "pack_corrupt_record";
            break;
        }
        uint32_t flags = get_u32_le(rh + 12);
        uint32_t bytes_used = get_u32_le(rh + 16);
        uint32_t buf_len = get_u32_le(rh + 20);
        uint64_t orig_dq_ns = get_u64_le(rh + 24);
        uint32_t exp_crc = get_u32_le(rh + 32);
        (void)orig_dq_ns;

        if (payload.size() < bytes_used) payload.resize(bytes_used);
        if (bytes_used > 0) {
            ifs.read(reinterpret_cast<char*>(payload.data()),
                     static_cast<std::streamsize>(bytes_used));
            if (ifs.gcount() != static_cast<std::streamsize>(bytes_used)) {
                st.exit_code = 4;
                st.exit_reason = "pack_truncated";
                break;
            }
        }

        if (next_tick > now) sleep_ns(next_tick - now);
        next_tick += period_ns;
        uint64_t dq_ns = now_mono_ns();

        uint8_t marker_ok = 1;
        sip::DropReason reason = sip::DropReason::NONE;
        if (bytes_used > 0 && sip::crc32_ieee(payload.data(), bytes_used) != exp_crc) {
            ++st.crc_bad;
            marker_ok = 0;
            reason = sip::DropReason::V4L2_ERROR_FLAG;
        } else {
            validate_mjpg_bytes(payload.data(), bytes_used, buf_len, flags,
                                marker_ok, reason, st);
        }

        sip::FrameRecord rec;
        std::memset(&rec, 0, sizeof(rec));
        rec.generation = gen;
        rec.sequence = synth_seq++;
        rec.buf_index = rec.sequence % 4U;
        rec.buf_length = buf_len;
        rec.bytes_used = bytes_used;
        rec.v4l2_flags = flags;
        rec.seq_delta = 1;
        rec.seq_reset = (rec.sequence == 0 && gen > 1) ? 1 : 0;
        rec.driver_ns = dq_ns;
        rec.dq_ns = dq_ns;
        rec.marker_ok = marker_ok;
        rec.drop_reason = static_cast<uint8_t>(reason);
        rec.consumer_delay_ms = cfg.consumer_delay_ms;

        ++st.raw_dequeued;
        st.total_bytes += bytes_used;

        sip::FrameRecord evicted;
        if (queue.push_drop_oldest(rec, payload.data(), bytes_used, evicted)) {
            csv.push(cfg.source_idx, evicted);
            ++st.queue_drop_oldest;
        }

        if (cfg.inline_delay_ms > 0) sleep_ms(cfg.inline_delay_ms);
    }

    st.wall_ns = now_mono_ns() - t_start;
    queue.request_stop();
    consumer.join();

    st.consumed = consumed.load();
    st.queue_max_depth = queue.max_depth();
    if (st.exit_code == 0 && st.raw_dequeued < cfg.min_frames) {
        st.exit_code = 5;
        st.exit_reason = "below_min_frames";
    }
}

void write_stream_json(std::ostringstream& js, const StreamConfig& cfg,
                       const StreamStats& st) {
    double wall_s = static_cast<double>(st.wall_ns) / 1e9;
    double fps = (wall_s > 0.0) ? (static_cast<double>(st.raw_dequeued) / wall_s) : 0.0;
    double mbps = (wall_s > 0.0) ? (static_cast<double>(st.total_bytes) * 8.0 / 1e6 / wall_s) : 0.0;
    js << "    \"" << json_escape(cfg.label) << "\": {\n"
       << "      \"spec\": \"" << json_escape(cfg.raw_spec) << "\",\n"
       << "      \"resolved_path\": \"" << json_escape(cfg.resolved_path) << "\",\n"
       << "      \"kind\": \"" << (cfg.kind == SourceKind::V4L2 ? "v4l2" : "pack_replay") << "\",\n"
       << "      \"driver\": \"" << json_escape(st.driver) << "\",\n"
       << "      \"card\": \"" << json_escape(st.card) << "\",\n"
       << "      \"bus_info\": \"" << json_escape(st.bus_info) << "\",\n"
       << "      \"act_fmt\": \"" << json_escape(st.act_fmt) << "\",\n"
       << "      \"act_width\": " << st.act_width << ",\n"
       << "      \"act_height\": " << st.act_height << ",\n"
       << "      \"queue_cap\": " << cfg.queue_cap << ",\n"
       << "      \"queue_max_depth\": " << st.queue_max_depth << ",\n"
       << "      \"consumer_delay_ms\": " << cfg.consumer_delay_ms << ",\n"
       << "      \"inline_delay_ms\": " << cfg.inline_delay_ms << ",\n"
       << "      \"wall_sec\": " << std::fixed << std::setprecision(4) << wall_s << ",\n"
       << "      \"raw_dequeued\": " << st.raw_dequeued << ",\n"
       << "      \"consumed\": " << st.consumed << ",\n"
       << "      \"queue_drop_oldest\": " << st.queue_drop_oldest << ",\n"
       << "      \"shutdown_unconsumed\": " << st.shutdown_unconsumed << ",\n"
       << "      \"total_bytes\": " << st.total_bytes << ",\n"
       << "      \"avg_fps\": " << std::setprecision(2) << fps << ",\n"
       << "      \"avg_mbps\": " << std::setprecision(3) << mbps << ",\n"
       << "      \"driver_seq_missing\": " << st.driver_seq_missing << ",\n"
       << "      \"driver_seq_resets\": " << st.driver_seq_resets << ",\n"
       << "      \"max_seq_jump\": " << st.max_seq_jump << ",\n"
       << "      \"v4l2_error_flags\": " << st.v4l2_error_flags << ",\n"
       << "      \"bytes_overflow\": " << st.bytes_overflow << ",\n"
       << "      \"bad_soi\": " << st.bad_soi << ",\n"
       << "      \"bad_eoi\": " << st.bad_eoi << ",\n"
       << "      \"multi_frame\": " << st.multi_frame << ",\n"
       << "      \"crc_bad\": " << st.crc_bad << ",\n"
       << "      \"poll_timeouts\": " << st.poll_timeouts << ",\n"
       << "      \"exit_reason\": \"" << st.exit_reason << "\",\n"
       << "      \"exit_code\": " << st.exit_code << "\n"
       << "    }";
}

void print_usage(const char* prog) {
    std::cerr
        << "Usage:\n"
        << "  " << prog << " --list-devices\n"
        << "  " << prog << " --left <v4l2:PATH|pack:PATH> [--right <v4l2:PATH|pack:PATH|none>]\n"
        << "       --csv-out <path> [--summary-json <path>] [--run-id <id>]\n"
        << "       [--duration <sec>] [--width <W>] [--height <H>] [--fps <F>]\n"
        << "       [--left-fps <F>] [--right-fps <F>] [--bufs <N>] [--queue-cap <N>]\n"
        << "       [--left-delay-ms <N>] [--right-delay-ms <N>]\n"
        << "       [--left-inline-delay-ms <N>] [--right-inline-delay-ms <N>]\n"
        << "       [--min-frames <N>]\n";
}

} // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    std::string run_id = "w03_run";
    std::string left_spec, right_spec = "none";
    std::string csv_out, summary_json;
    uint32_t width = 640, height = 480, fps = 25, left_fps = 0, right_fps = 0;
    uint32_t bufs = 4, queue_cap = 8, min_frames = 10;
    uint32_t left_delay = 0, right_delay = 0, left_inline = 0, right_inline = 0;
    double duration_s = 10.0;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](const char* flag) -> const char* {
            if (i + 1 >= argc) {
                std::cerr << "[CLI ERROR] missing value for " << flag << "\n";
                return NULL;
            }
            return argv[++i];
        };
        if (a == "--list-devices") return list_stable_devices();
        else if (a == "--run-id") { const char* v = need("--run-id"); if (!v) return 2; run_id = v; }
        else if (a == "--left") { const char* v = need("--left"); if (!v) return 2; left_spec = v; }
        else if (a == "--right") { const char* v = need("--right"); if (!v) return 2; right_spec = v; }
        else if (a == "--csv-out") { const char* v = need("--csv-out"); if (!v) return 2; csv_out = v; }
        else if (a == "--summary-json") { const char* v = need("--summary-json"); if (!v) return 2; summary_json = v; }
        else if (a == "--width") { const char* v = need("--width"); if (!v) return 2; width = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--height") { const char* v = need("--height"); if (!v) return 2; height = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--fps") { const char* v = need("--fps"); if (!v) return 2; fps = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--left-fps") { const char* v = need("--left-fps"); if (!v) return 2; left_fps = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--right-fps") { const char* v = need("--right-fps"); if (!v) return 2; right_fps = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--bufs") { const char* v = need("--bufs"); if (!v) return 2; bufs = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--queue-cap") { const char* v = need("--queue-cap"); if (!v) return 2; queue_cap = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--min-frames") { const char* v = need("--min-frames"); if (!v) return 2; min_frames = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--left-delay-ms") { const char* v = need("--left-delay-ms"); if (!v) return 2; left_delay = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--right-delay-ms") { const char* v = need("--right-delay-ms"); if (!v) return 2; right_delay = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--left-inline-delay-ms") { const char* v = need("--left-inline-delay-ms"); if (!v) return 2; left_inline = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--right-inline-delay-ms") { const char* v = need("--right-inline-delay-ms"); if (!v) return 2; right_inline = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--duration") { const char* v = need("--duration"); if (!v) return 2; duration_s = std::stod(v); }
        else if (a == "--help" || a == "-h") { print_usage(argv[0]); return 0; }
        else { std::cerr << "[CLI ERROR] unknown option: " << a << "\n"; return 2; }
    }

    if (left_spec.empty() || csv_out.empty() || queue_cap < 1 || duration_s <= 0.0) {
        print_usage(argv[0]);
        return 2;
    }

    StreamConfig lcfg, rcfg;
    lcfg.label = "left"; lcfg.source_idx = 0; lcfg.raw_spec = left_spec;
    rcfg.label = "right"; rcfg.source_idx = 1; rcfg.raw_spec = right_spec;
    if (!parse_stream_spec(left_spec, lcfg.kind, lcfg.path) || lcfg.kind == SourceKind::NONE) {
        std::cerr << "[CLI ERROR] invalid --left spec: " << left_spec << "\n";
        return 2;
    }
    if (!parse_stream_spec(right_spec, rcfg.kind, rcfg.path)) {
        std::cerr << "[CLI ERROR] invalid --right spec: " << right_spec << "\n";
        return 2;
    }
    lcfg.resolved_path = resolve_path(lcfg.path);
    if (rcfg.kind != SourceKind::NONE) {
        rcfg.resolved_path = resolve_path(rcfg.path);
        if (lcfg.kind == SourceKind::V4L2 && rcfg.kind == SourceKind::V4L2 &&
            lcfg.resolved_path == rcfg.resolved_path) {
            std::cerr << "[CLI ERROR] --left and --right resolve to the same V4L2 device: "
                      << lcfg.resolved_path << "\n";
            return 2;
        }
    }

    lcfg.width = rcfg.width = width;
    lcfg.height = rcfg.height = height;
    lcfg.fps = (left_fps > 0) ? left_fps : fps;
    rcfg.fps = (right_fps > 0) ? right_fps : fps;
    lcfg.bufs = rcfg.bufs = bufs;
    lcfg.queue_cap = rcfg.queue_cap = queue_cap;
    lcfg.min_frames = rcfg.min_frames = min_frames;
    lcfg.duration_s = rcfg.duration_s = duration_s;
    lcfg.consumer_delay_ms = left_delay;
    rcfg.consumer_delay_ms = right_delay;
    lcfg.inline_delay_ms = left_inline;
    rcfg.inline_delay_ms = right_inline;

    ProcStatus st_before = read_proc_status();
    SharedCsvWriter csv(run_id, "left", "right", 131072);
    if (!csv.open(csv_out)) return 1;

    StreamStats lst, rst;
    struct rusage ru0;
    getrusage(RUSAGE_SELF, &ru0);
    uint64_t t0 = now_mono_ns();

    std::thread lt([&]() {
        if (lcfg.kind == SourceKind::V4L2) run_v4l2_stream(lcfg, csv, lst);
        else run_pack_replay_stream(lcfg, csv, lst);
    });
    std::thread rt;
    if (rcfg.kind != SourceKind::NONE) {
        rt = std::thread([&]() {
            if (rcfg.kind == SourceKind::V4L2) run_v4l2_stream(rcfg, csv, rst);
            else run_pack_replay_stream(rcfg, csv, rst);
        });
    }

    lt.join();
    if (rt.joinable()) rt.join();

    uint64_t t1 = now_mono_ns();
    struct rusage ru1;
    getrusage(RUSAGE_SELF, &ru1);
    ProcStatus st_during = read_proc_status();
    csv.stop_and_close();
    ProcStatus st_after = read_proc_status();

    double wall_s = static_cast<double>(t1 - t0) / 1e9;
    double proc_utime = timeval_to_sec(ru1.ru_utime) - timeval_to_sec(ru0.ru_utime);
    double proc_stime = timeval_to_sec(ru1.ru_stime) - timeval_to_sec(ru0.ru_stime);
    double proc_cpu_pct = (wall_s > 0.0) ? (100.0 * (proc_utime + proc_stime) / wall_s) : 0.0;

    uint64_t total_raw = lst.raw_dequeued + rst.raw_dequeued;
    uint64_t total_acc = lst.consumed + lst.queue_drop_oldest + lst.shutdown_unconsumed +
                         rst.consumed + rst.queue_drop_oldest + rst.shutdown_unconsumed;
    uint64_t total_bytes = lst.total_bytes + rst.total_bytes;
    double total_mbps = (wall_s > 0.0) ? (static_cast<double>(total_bytes) * 8.0 / 1e6 / wall_s) : 0.0;

    int exit_code = 0;
    std::string exit_reason = "completed";
    if (lst.exit_code != 0) { exit_code = lst.exit_code; exit_reason = "left:" + lst.exit_reason; }
    else if (rcfg.kind != SourceKind::NONE && rst.exit_code != 0) { exit_code = rst.exit_code; exit_reason = "right:" + rst.exit_reason; }
    else if (g_signal_num != 0) { exit_code = 128 + static_cast<int>(g_signal_num); exit_reason = "signal_early"; }
    else if (csv.io_error()) { exit_code = 4; exit_reason = "csv_io_error"; }
    else if (csv.dropped() > 0) { exit_code = 5; exit_reason = "logger_dropped"; }
    else if (total_acc != total_raw || csv.rows_written() != total_raw) {
        exit_code = 5;
        exit_reason = "accounting_mismatch";
    }

    std::ostringstream js;
    js << "{\n"
       << "  \"run_id\": \"" << json_escape(run_id) << "\",\n"
       << "  \"dual_mode\": " << (rcfg.kind != SourceKind::NONE ? "true" : "false") << ",\n"
       << "  \"wall_sec\": " << std::fixed << std::setprecision(4) << wall_s << ",\n"
       << "  \"total_raw_dequeued\": " << total_raw << ",\n"
       << "  \"total_bytes\": " << total_bytes << ",\n"
       << "  \"total_mbps\": " << std::setprecision(3) << total_mbps << ",\n"
       << "  \"csv_rows_written\": " << csv.rows_written() << ",\n"
       << "  \"logger_dropped\": " << csv.dropped() << ",\n"
       << "  \"proc_cpu_pct\": " << std::setprecision(2) << proc_cpu_pct << ",\n"
       << "  \"rss_before_kb\": " << st_before.vm_rss_kb << ",\n"
       << "  \"rss_after_kb\": " << st_after.vm_rss_kb << ",\n"
       << "  \"vm_hwm_kb\": " << st_during.vm_hwm_kb << ",\n"
       << "  \"fd_before\": " << st_before.fd_count << ",\n"
       << "  \"fd_after\": " << st_after.fd_count << ",\n"
       << "  \"streams\": {\n";
    write_stream_json(js, lcfg, lst);
    if (rcfg.kind != SourceKind::NONE) {
        js << ",\n";
        write_stream_json(js, rcfg, rst);
    }
    js << "\n  },\n"
       << "  \"exit_reason\": \"" << json_escape(exit_reason) << "\",\n"
       << "  \"exit_code\": " << exit_code << "\n"
       << "}\n";

    std::string out = js.str();
    if (!summary_json.empty()) {
        std::ofstream jfs(summary_json.c_str(), std::ios::out | std::ios::trunc);
        if (jfs.is_open()) {
            jfs << out;
            jfs.close();
        }
    }
    std::cout << out;
    return exit_code;
}
