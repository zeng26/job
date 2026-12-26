#include "w01_frame_types.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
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
#include <condition_variable>
#include <poll.h>
#include <sstream>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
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
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0;
    }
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
        if (line.compare(0, 6, "VmRSS:") == 0) {
            st.vm_rss_kb = parse_kb_line(line);
        } else if (line.compare(0, 6, "VmHWM:") == 0) {
            st.vm_hwm_kb = parse_kb_line(line);
        }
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

// ---------------------------------------------------------------------------
// V4L2 RAII Device wrapper
// ---------------------------------------------------------------------------
enum class BufferOwner {
    DRIVER,
    APPLICATION
};

enum class PollStatus {
    READY,
    TIMEOUT,
    INTERRUPTED,
    FATAL_ERROR
};

enum class DqStatus {
    OK,
    AGAIN,
    ERROR
};

struct MmapBuffer {
    void* start = NULL;
    size_t length = 0;
    BufferOwner owner = BufferOwner::DRIVER;
};

struct RawFrame {
    uint32_t buffer_index = 0;
    uint32_t buf_length = 0;
    uint32_t bytes_used = 0;
    uint32_t sequence = 0;
    uint32_t v4l2_flags = 0;
    uint64_t driver_ns = 0;
    uint64_t dq_ns = 0;
    const uint8_t* data = NULL;
};

class V4l2Device {
public:
    V4l2Device()
        : fd_(-1),
          streaming_(false),
          width_(0),
          height_(0),
          stride_(0),
          sizeimage_(0),
          pixfmt_(0),
          neg_fps_(0.0) {}

    ~V4l2Device() { close_device(); }

    V4l2Device(const V4l2Device&) = delete;
    V4l2Device& operator=(const V4l2Device&) = delete;

    bool open_device(const std::string& path) {
        close_device();
        dev_path_ = path;
        fd_ = open(path.c_str(), O_RDWR | O_NONBLOCK, 0);
        if (fd_ < 0) {
            std::cerr << "[V4L2 FATAL] open(" << path << ") failed: "
                      << std::strerror(errno) << "\n";
            return false;
        }
        struct v4l2_capability cap;
        std::memset(&cap, 0, sizeof(cap));
        if (xioctl(VIDIOC_QUERYCAP, &cap) < 0) {
            std::cerr << "[V4L2 FATAL] VIDIOC_QUERYCAP failed: "
                      << std::strerror(errno) << "\n";
            close_device();
            return false;
        }
        uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS)
                            ? cap.device_caps
                            : cap.capabilities;
        if (!(caps & V4L2_CAP_VIDEO_CAPTURE) || !(caps & V4L2_CAP_STREAMING)) {
            std::cerr << "[V4L2 FATAL] device lacks VIDEO_CAPTURE or STREAMING\n";
            close_device();
            return false;
        }
        driver_ = reinterpret_cast<const char*>(cap.driver);
        card_ = reinterpret_cast<const char*>(cap.card);
        bus_info_ = reinterpret_cast<const char*>(cap.bus_info);
        return true;
    }

    bool set_format(uint32_t w, uint32_t h, uint32_t pixfmt, bool force_s_fmt) {
        if (fd_ < 0) return false;
        struct v4l2_format cur;
        std::memset(&cur, 0, sizeof(cur));
        cur.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (!force_s_fmt && xioctl(VIDIOC_G_FMT, &cur) == 0 &&
            cur.fmt.pix.width == w &&
            cur.fmt.pix.height == h &&
            cur.fmt.pix.pixelformat == pixfmt) {
            width_ = cur.fmt.pix.width;
            height_ = cur.fmt.pix.height;
            stride_ = cur.fmt.pix.bytesperline;
            sizeimage_ = cur.fmt.pix.sizeimage;
            pixfmt_ = cur.fmt.pix.pixelformat;
            std::cout << "[V4L2] Current format already matches " << width_ << "x"
                      << height_ << " " << sip::fourcc_to_string(pixfmt_)
                      << " (skipping redundant S_FMT)\n";
            return true;
        }

        struct v4l2_format fmt;
        int ret = -1;
        for (int attempt = 1; attempt <= 3; ++attempt) {
            std::memset(&fmt, 0, sizeof(fmt));
            fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            fmt.fmt.pix.width = w;
            fmt.fmt.pix.height = h;
            fmt.fmt.pix.pixelformat = pixfmt;
            fmt.fmt.pix.field = V4L2_FIELD_NONE;
            ret = xioctl(VIDIOC_S_FMT, &fmt);
            if (ret == 0) break;
            std::cerr << "[V4L2 WARN] VIDIOC_S_FMT attempt #" << attempt
                      << " failed: " << std::strerror(errno) << "\n";
            if (attempt < 3) sleep_ms(250);
        }
        if (ret < 0) {
            std::cerr << "[V4L2 FATAL] VIDIOC_S_FMT failed after retries\n";
            return false;
        }

        width_ = fmt.fmt.pix.width;
        height_ = fmt.fmt.pix.height;
        stride_ = fmt.fmt.pix.bytesperline;
        sizeimage_ = fmt.fmt.pix.sizeimage;
        pixfmt_ = fmt.fmt.pix.pixelformat;

        if (width_ != w || height_ != h || pixfmt_ != pixfmt) {
            std::cerr << "[V4L2 WARN] Driver adjusted format: requested "
                      << w << "x" << h << " " << sip::fourcc_to_string(pixfmt)
                      << ", got " << width_ << "x" << height_ << " "
                      << sip::fourcc_to_string(pixfmt_) << "\n";
        }
        return true;
    }

    void set_fps(uint32_t req_fps) {
        if (fd_ < 0 || req_fps == 0) return;
        struct v4l2_streamparm sp;
        std::memset(&sp, 0, sizeof(sp));
        sp.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        sp.parm.capture.timeperframe.numerator = 1;
        sp.parm.capture.timeperframe.denominator = req_fps;
        if (xioctl(VIDIOC_S_PARM, &sp) == 0 &&
            sp.parm.capture.timeperframe.numerator > 0) {
            neg_fps_ = static_cast<double>(sp.parm.capture.timeperframe.denominator) /
                       static_cast<double>(sp.parm.capture.timeperframe.numerator);
            return;
        }
        std::memset(&sp, 0, sizeof(sp));
        sp.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (xioctl(VIDIOC_G_PARM, &sp) == 0 &&
            sp.parm.capture.timeperframe.numerator > 0) {
            neg_fps_ = static_cast<double>(sp.parm.capture.timeperframe.denominator) /
                       static_cast<double>(sp.parm.capture.timeperframe.numerator);
        }
    }

    bool request_and_mmap(uint32_t count) {
        if (fd_ < 0) return false;
        struct v4l2_requestbuffers req;
        std::memset(&req, 0, sizeof(req));
        req.count = count;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        if (xioctl(VIDIOC_REQBUFS, &req) < 0) {
            std::cerr << "[V4L2 FATAL] VIDIOC_REQBUFS failed: "
                      << std::strerror(errno) << "\n";
            return false;
        }
        if (req.count < 2) {
            std::cerr << "[V4L2 FATAL] insufficient mmap buffers: " << req.count << "\n";
            return false;
        }
        buffers_.resize(req.count);
        for (uint32_t i = 0; i < req.count; ++i) {
            struct v4l2_buffer buf;
            std::memset(&buf, 0, sizeof(buf));
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = i;
            if (xioctl(VIDIOC_QUERYBUF, &buf) < 0) {
                std::cerr << "[V4L2 FATAL] VIDIOC_QUERYBUF(" << i << ") failed: "
                          << std::strerror(errno) << "\n";
                return false;
            }
            void* p = mmap(NULL, buf.length, PROT_READ | PROT_WRITE,
                           MAP_SHARED, fd_, buf.m.offset);
            if (p == MAP_FAILED) {
                std::cerr << "[V4L2 FATAL] mmap(" << i << ") failed: "
                          << std::strerror(errno) << "\n";
                return false;
            }
            buffers_[i].start = p;
            buffers_[i].length = buf.length;
            buffers_[i].owner = BufferOwner::DRIVER;
        }
        return true;
    }

    size_t max_buffer_length() const {
        size_t m = 0;
        for (size_t i = 0; i < buffers_.size(); ++i) {
            if (buffers_[i].length > m) m = buffers_[i].length;
        }
        return m;
    }

    bool start_streaming() {
        if (fd_ < 0 || buffers_.empty()) return false;
        for (size_t i = 0; i < buffers_.size(); ++i) {
            struct v4l2_buffer buf;
            std::memset(&buf, 0, sizeof(buf));
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = static_cast<uint32_t>(i);
            if (xioctl(VIDIOC_QBUF, &buf) < 0) {
                std::cerr << "[V4L2 FATAL] initial QBUF(" << i << ") failed: "
                          << std::strerror(errno) << "\n";
                return false;
            }
            buffers_[i].owner = BufferOwner::DRIVER;
        }
        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (xioctl(VIDIOC_STREAMON, &type) < 0) {
            std::cerr << "[V4L2 FATAL] VIDIOC_STREAMON failed: "
                      << std::strerror(errno) << "\n";
            return false;
        }
        streaming_ = true;
        return true;
    }

    PollStatus poll_frame(int timeout_ms) {
        if (fd_ < 0 || !streaming_) return PollStatus::FATAL_ERROR;
        struct pollfd pfd;
        pfd.fd = fd_;
        pfd.events = POLLIN | POLLPRI;
        pfd.revents = 0;
        int r = poll(&pfd, 1, timeout_ms);
        if (r < 0) {
            if (errno == EINTR) return PollStatus::INTERRUPTED;
            std::cerr << "[V4L2 FATAL] poll failed: " << std::strerror(errno) << "\n";
            return PollStatus::FATAL_ERROR;
        }
        if (r == 0) return PollStatus::TIMEOUT;
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            std::cerr << "[V4L2 FATAL] poll revents=0x" << std::hex
                      << pfd.revents << std::dec << "\n";
            return PollStatus::FATAL_ERROR;
        }
        return (pfd.revents & POLLIN) ? PollStatus::READY : PollStatus::TIMEOUT;
    }

    DqStatus dequeue_frame(RawFrame& out) {
        if (fd_ < 0 || !streaming_) return DqStatus::ERROR;
        struct v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        if (xioctl(VIDIOC_DQBUF, &buf) < 0) {
            if (errno == EAGAIN) return DqStatus::AGAIN;
            std::cerr << "[V4L2 FATAL] VIDIOC_DQBUF failed: "
                      << std::strerror(errno) << "\n";
            return DqStatus::ERROR;
        }
        uint64_t dq_ns = now_mono_ns();
        if (buf.index >= buffers_.size()) {
            std::cerr << "[V4L2 FATAL] invalid buf.index=" << buf.index << "\n";
            return DqStatus::ERROR;
        }
        buffers_[buf.index].owner = BufferOwner::APPLICATION;
        out.buffer_index = buf.index;
        out.buf_length = static_cast<uint32_t>(buffers_[buf.index].length);
        out.bytes_used = buf.bytesused;
        out.sequence = buf.sequence;
        out.v4l2_flags = buf.flags;
        out.driver_ns = static_cast<uint64_t>(buf.timestamp.tv_sec) * 1000000000ULL +
                        static_cast<uint64_t>(buf.timestamp.tv_usec) * 1000ULL;
        out.dq_ns = dq_ns;
        out.data = static_cast<const uint8_t*>(buffers_[buf.index].start);
        return DqStatus::OK;
    }

    bool requeue_frame(uint32_t idx) {
        if (fd_ < 0 || !streaming_) return false;
        if (idx >= buffers_.size()) return false;
        if (buffers_[idx].owner != BufferOwner::APPLICATION) {
            std::cerr << "[V4L2 FATAL] ownership violation on QBUF idx=" << idx << "\n";
            return false;
        }
        struct v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = idx;
        if (xioctl(VIDIOC_QBUF, &buf) < 0) {
            std::cerr << "[V4L2 FATAL] VIDIOC_QBUF(" << idx << ") failed: "
                      << std::strerror(errno) << "\n";
            return false;
        }
        buffers_[idx].owner = BufferOwner::DRIVER;
        return true;
    }

    bool stop_streaming() {
        if (fd_ < 0 || !streaming_) return true;
        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        int r = xioctl(VIDIOC_STREAMOFF, &type);
        streaming_ = false;
        if (r < 0) {
            std::cerr << "[V4L2 WARN] VIDIOC_STREAMOFF failed: "
                      << std::strerror(errno) << "\n";
            return false;
        }
        return true;
    }

    void close_device() {
        if (streaming_) {
            stop_streaming();
        }
        for (size_t i = 0; i < buffers_.size(); ++i) {
            if (buffers_[i].start != NULL) {
                munmap(buffers_[i].start, buffers_[i].length);
                buffers_[i].start = NULL;
            }
        }
        buffers_.clear();
        if (fd_ >= 0) {
            struct v4l2_requestbuffers req;
            std::memset(&req, 0, sizeof(req));
            req.count = 0;
            req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            req.memory = V4L2_MEMORY_MMAP;
            xioctl(VIDIOC_REQBUFS, &req);
            close(fd_);
            fd_ = -1;
        }
    }

    uint32_t width() const { return width_; }
    uint32_t height() const { return height_; }
    uint32_t stride() const { return stride_; }
    uint32_t sizeimage() const { return sizeimage_; }
    uint32_t pixfmt() const { return pixfmt_; }
    double neg_fps() const { return neg_fps_; }
    size_t buffer_count() const { return buffers_.size(); }
    const std::string& driver() const { return driver_; }
    const std::string& card() const { return card_; }
    const std::string& bus_info() const { return bus_info_; }

private:
    int xioctl(unsigned long request, void* arg) {
        int r;
        do {
            r = ioctl(fd_, request, arg);
        } while (r == -1 && errno == EINTR);
        return r;
    }

    int fd_;
    bool streaming_;
    std::string dev_path_;
    std::string driver_;
    std::string card_;
    std::string bus_info_;
    uint32_t width_;
    uint32_t height_;
    uint32_t stride_;
    uint32_t sizeimage_;
    uint32_t pixfmt_;
    double neg_fps_;
    std::vector<MmapBuffer> buffers_;
};

// ---------------------------------------------------------------------------
// Capture-stage frame validation (no blind 4 KiB minimum threshold!)
// ---------------------------------------------------------------------------
void validate_frame(const RawFrame& f, uint32_t pixfmt, uint32_t height, uint32_t stride,
                    uint32_t width, uint8_t& marker_ok, sip::DropReason& reason) {
    if ((f.v4l2_flags & V4L2_BUF_FLAG_ERROR) != 0U) {
        marker_ok = 0;
        reason = sip::DropReason::V4L2_ERROR_FLAG;
        return;
    }
    if (f.bytes_used > f.buf_length) {
        marker_ok = 0;
        reason = sip::DropReason::BYTES_OVERFLOW;
        return;
    }
    if (pixfmt == V4L2_PIX_FMT_MJPEG) {
        if (f.data == NULL || f.bytes_used < 4U ||
            f.data[0] != 0xFFU || f.data[1] != 0xD8U) {
            marker_ok = 0;
            reason = sip::DropReason::BAD_JPEG_SOI;
            return;
        }
        // Allow trailing 0x00 padding emitted by some UVC MJPEG firmwares.
        size_t tail = f.bytes_used;
        while (tail >= 2U && f.data[tail - 1] == 0x00U) {
            --tail;
        }
        if (tail < 2U || f.data[tail - 2] != 0xFFU || f.data[tail - 1] != 0xD9U) {
            marker_ok = 0;
            reason = sip::DropReason::BAD_JPEG_EOI;
            return;
        }
        marker_ok = 1;
        reason = sip::DropReason::NONE;
        return;
    }
    if (pixfmt == V4L2_PIX_FMT_YUYV) {
        size_t min_bytes = (stride > 0U)
                               ? static_cast<size_t>(stride) * height
                               : static_cast<size_t>(width) * height * 2U;
        if (f.bytes_used < min_bytes) {
            marker_ok = 0;
            reason = sip::DropReason::BAD_YUYV_SIZE;
            return;
        }
        marker_ok = 1;
        reason = sip::DropReason::NONE;
        return;
    }
    marker_ok = 1;
    reason = sip::DropReason::NONE;
}

// ---------------------------------------------------------------------------
// Async batched CSV writer (preallocated ring, zero capture-loop heap alloc)
// ---------------------------------------------------------------------------
class AsyncCsvWriter {
public:
    AsyncCsvWriter(const std::string& run_id, const std::string& source, size_t cap)
        : run_id_(run_id),
          source_(source),
          ring_(cap),
          head_(0),
          tail_(0),
          count_(0),
          stop_(false),
          io_error_(false),
          rows_written_(0),
          dropped_(0) {}

    ~AsyncCsvWriter() { stop_and_close(); }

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
        worker_ = std::thread(&AsyncCsvWriter::run, this);
        return true;
    }

    bool push(const sip::FrameRecord& rec) {
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (count_ >= ring_.size()) {
                ++dropped_;
                return false;
            }
            ring_[tail_] = rec;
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
        std::vector<sip::FrameRecord> batch;
        batch.reserve(1024);
        std::string chunk;
        chunk.reserve(131072);
        uint64_t last_flush_ns = now_mono_ns();

        for (;;) {
            batch.clear();
            {
                std::unique_lock<std::mutex> lk(mu_);
                cv_.wait_for(lk, std::chrono::milliseconds(50), [this]() {
                    return count_ > 0 || stop_;
                });
                size_t take = std::min(count_, static_cast<size_t>(1024));
                for (size_t i = 0; i < take; ++i) {
                    batch.push_back(ring_[head_]);
                    head_ = (head_ + 1) % ring_.size();
                }
                count_ -= take;
                if (take == 0 && stop_) {
                    break;
                }
            }
            if (!batch.empty()) {
                chunk.clear();
                char line[384];
                for (size_t i = 0; i < batch.size(); ++i) {
                    const sip::FrameRecord& r = batch[i];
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
                        source_.c_str(),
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
                        chunk.append(line, static_cast<size_t>(std::min(n, static_cast<int>(sizeof(line) - 1))));
                    }
                }
                ofs_.write(chunk.data(), static_cast<std::streamsize>(chunk.size()));
                if (!ofs_.good()) {
                    io_error_ = true;
                } else {
                    rows_written_.fetch_add(static_cast<uint64_t>(batch.size()));
                }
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
    std::string source_;
    std::ofstream ofs_;
    std::vector<sip::FrameRecord> ring_;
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
// Bounded DropOldest frame pool (decouples capture DQBUF/QBUF from consumer)
// ---------------------------------------------------------------------------
struct FrameSlot {
    sip::FrameRecord rec;
    std::vector<uint8_t> payload;
    uint32_t payload_len;
    bool save_this_frame;

    FrameSlot() : payload_len(0), save_this_frame(false) {
        std::memset(&rec, 0, sizeof(rec));
    }
};

class BoundedFramePool {
public:
    BoundedFramePool(size_t capacity, size_t slot_bytes)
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

    // Returns true if an older frame was evicted (written to evicted_out).
    bool push_drop_oldest(sip::FrameRecord& rec, const uint8_t* src, uint32_t bytes_to_copy,
                          bool save_flag, sip::FrameRecord& evicted_out) {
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
        if (src != NULL && bytes_to_copy > 0) {
            if (bytes_to_copy <= slot_bytes_) {
                std::memcpy(dst.payload.data(), src, bytes_to_copy);
                copy_len = bytes_to_copy;
            } else {
                rec.drop_reason = static_cast<uint8_t>(sip::DropReason::PAYLOAD_POOL_TOO_SMALL);
                copy_len = 0;
            }
        }
        rec.queue_depth = static_cast<uint32_t>(count_ + 1);
        dst.rec = rec;
        dst.payload_len = copy_len;
        dst.save_this_frame = save_flag;
        tail_ = (tail_ + 1) % slots_.size();
        ++count_;
        if (count_ > max_depth_) max_depth_ = count_;
        cv_.notify_one();
        return evicted;
    }

    // Blocks until a frame arrives or stop is requested and queue is drained.
    bool pop_wait(sip::FrameRecord& rec_out, std::vector<uint8_t>& buf_out,
                  uint32_t& len_out, bool& save_out) {
        std::unique_lock<std::mutex> lk(mu_);
        cv_.wait(lk, [this]() {
            return count_ > 0 || stop_;
        });
        if (count_ == 0) return false;
        FrameSlot& src = slots_[head_];
        rec_out = src.rec;
        len_out = src.payload_len;
        save_out = src.save_this_frame;
        if (len_out > 0) {
            if (buf_out.size() < len_out) buf_out.resize(len_out);
            std::memcpy(buf_out.data(), src.payload.data(), len_out);
        }
        head_ = (head_ + 1) % slots_.size();
        --count_;
        return true;
    }

    void request_stop() {
        std::lock_guard<std::mutex> lk(mu_);
        stop_ = true;
        cv_.notify_all();
    }

    void drain_remaining(std::vector<sip::FrameRecord>& out) {
        std::lock_guard<std::mutex> lk(mu_);
        while (count_ > 0) {
            sip::FrameRecord r = slots_[head_].rec;
            r.publish_ns = 0;
            r.drop_reason = static_cast<uint8_t>(sip::DropReason::SHUTDOWN_UNCONSUMED);
            out.push_back(r);
            head_ = (head_ + 1) % slots_.size();
            --count_;
        }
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
// CLI config
// ---------------------------------------------------------------------------
struct Config {
    std::string dev = "/dev/video0";
    std::string run_id = "w01_run";
    std::string source = "cam0";
    std::string fmt_str = "MJPG";
    std::string csv_out;
    std::string pack_out;
    std::string summary_json;
    uint32_t width = 640;
    uint32_t height = 480;
    uint32_t fps = 30;
    uint32_t bufs = 4;
    uint32_t generation = 1;
    uint32_t queue_cap = 8;
    uint32_t max_slot_bytes = 8U * 1024U * 1024U;
    uint32_t save_every = 1;
    uint32_t consumer_delay_ms = 0;
    uint32_t inline_delay_ms = 0;
    uint32_t max_timeouts = 6;
    uint64_t max_frames = 0;
    uint64_t min_frames = 1;
    double duration_s = 10.0;
    bool force_s_fmt = false;
    bool allow_short = false;
    bool drain_on_stop = false;
};

void print_usage(const char* prog) {
    std::cerr
        << "Usage: " << prog << " [options]\n"
        << "  --dev <path>              V4L2 device node (default /dev/video0)\n"
        << "  --run-id <str>            Run identifier stored in CSV (default w01_run)\n"
        << "  --source <str>            Source label stored in CSV (default cam0)\n"
        << "  --fmt <MJPG|YUYV>         Pixel format (default MJPG)\n"
        << "  --width <N>               Width (default 640)\n"
        << "  --height <N>              Height (default 480)\n"
        << "  --fps <N>                 Requested FPS via S_PARM (default 30)\n"
        << "  --bufs <N>                V4L2 MMAP buffer count (default 4)\n"
        << "  --generation <N>          Generation tag (default 1)\n"
        << "  --duration <sec>          Capture duration in seconds (default 10)\n"
        << "  --max-frames <N>          Stop after N dequeued frames (0=unlimited)\n"
        << "  --min-frames <N>          Minimum dequeued frames for exit 0 (default 1)\n"
        << "  --csv-out <path>          Output CSV path (required)\n"
        << "  --pack-out <path>         Optional .mjpgpack output path\n"
        << "  --save-every <N>          Save every Nth frame to pack-out (0=disable, default 1)\n"
        << "  --summary-json <path>     Optional summary JSON output path\n"
        << "  --queue-cap <N>           Bounded consumer queue capacity (default 8)\n"
        << "  --consumer-delay-ms <N>   Sleep N ms per frame in consumer thread (default 0)\n"
        << "  --inline-delay-ms <N>     Sleep N ms before QBUF on capture thread (default 0)\n"
        << "  --max-timeouts <N>        Consecutive poll timeouts before fatal exit 3 (default 6)\n"
        << "  --force-s-fmt             Always call VIDIOC_S_FMT even if G_FMT matches\n"
        << "  --allow-short             Do not treat early SIGINT/SIGTERM as error exit\n"
        << "  --drain-on-stop           Mark remaining queued frames shutdown_unconsumed instead of draining\n";
}

bool parse_args(int argc, char* argv[], Config& cfg) {
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](const char* flag) -> const char* {
            if (i + 1 >= argc) {
                std::cerr << "[CLI ERROR] missing value for " << flag << "\n";
                return NULL;
            }
            return argv[++i];
        };
        if (a == "--dev") { const char* v = need("--dev"); if (!v) return false; cfg.dev = v; }
        else if (a == "--run-id") { const char* v = need("--run-id"); if (!v) return false; cfg.run_id = v; }
        else if (a == "--source") { const char* v = need("--source"); if (!v) return false; cfg.source = v; }
        else if (a == "--fmt") { const char* v = need("--fmt"); if (!v) return false; cfg.fmt_str = v; }
        else if (a == "--csv-out") { const char* v = need("--csv-out"); if (!v) return false; cfg.csv_out = v; }
        else if (a == "--pack-out") { const char* v = need("--pack-out"); if (!v) return false; cfg.pack_out = v; }
        else if (a == "--summary-json") { const char* v = need("--summary-json"); if (!v) return false; cfg.summary_json = v; }
        else if (a == "--width") { const char* v = need("--width"); if (!v) return false; cfg.width = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--height") { const char* v = need("--height"); if (!v) return false; cfg.height = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--fps") { const char* v = need("--fps"); if (!v) return false; cfg.fps = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--bufs") { const char* v = need("--bufs"); if (!v) return false; cfg.bufs = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--generation") { const char* v = need("--generation"); if (!v) return false; cfg.generation = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--duration") { const char* v = need("--duration"); if (!v) return false; cfg.duration_s = std::stod(v); }
        else if (a == "--max-frames") { const char* v = need("--max-frames"); if (!v) return false; cfg.max_frames = static_cast<uint64_t>(std::stoull(v)); }
        else if (a == "--min-frames") { const char* v = need("--min-frames"); if (!v) return false; cfg.min_frames = static_cast<uint64_t>(std::stoull(v)); }
        else if (a == "--queue-cap") { const char* v = need("--queue-cap"); if (!v) return false; cfg.queue_cap = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--save-every") { const char* v = need("--save-every"); if (!v) return false; cfg.save_every = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--consumer-delay-ms") { const char* v = need("--consumer-delay-ms"); if (!v) return false; cfg.consumer_delay_ms = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--inline-delay-ms") { const char* v = need("--inline-delay-ms"); if (!v) return false; cfg.inline_delay_ms = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--max-timeouts") { const char* v = need("--max-timeouts"); if (!v) return false; cfg.max_timeouts = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--force-s-fmt") { cfg.force_s_fmt = true; }
        else if (a == "--allow-short") { cfg.allow_short = true; }
        else if (a == "--drain-on-stop") { cfg.drain_on_stop = true; }
        else if (a == "--help" || a == "-h") { print_usage(argv[0]); return false; }
        else {
            std::cerr << "[CLI ERROR] unknown option: " << a << "\n";
            return false;
        }
    }
    if (cfg.csv_out.empty()) {
        std::cerr << "[CLI ERROR] --csv-out is required\n";
        return false;
    }
    if (cfg.queue_cap < 1) {
        std::cerr << "[CLI ERROR] --queue-cap must be >= 1\n";
        return false;
    }
    if (cfg.max_timeouts < 1) {
        std::cerr << "[CLI ERROR] --max-timeouts must be >= 1\n";
        return false;
    }
    if (cfg.duration_s <= 0.0 && cfg.max_frames == 0) {
        std::cerr << "[CLI ERROR] specify positive --duration or --max-frames\n";
        return false;
    }
    return true;
}

} // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    Config cfg;
    if (!parse_args(argc, argv, cfg)) {
        return 2;
    }

    uint32_t pixfmt = 0;
    if (cfg.fmt_str == "MJPG" || cfg.fmt_str == "MJPEG") {
        pixfmt = V4L2_PIX_FMT_MJPEG;
    } else if (cfg.fmt_str == "YUYV") {
        pixfmt = V4L2_PIX_FMT_YUYV;
    } else {
        std::cerr << "[CLI ERROR] unsupported --fmt: " << cfg.fmt_str << "\n";
        return 2;
    }

    const bool save_pack = (!cfg.pack_out.empty() && cfg.save_every > 0);
    const bool use_queue = (save_pack || cfg.consumer_delay_ms > 0);

    ProcStatus st_before = read_proc_status();

    V4l2Device dev;
    if (!dev.open_device(cfg.dev) ||
        !dev.set_format(cfg.width, cfg.height, pixfmt, cfg.force_s_fmt)) {
        return 1;
    }
    dev.set_fps(cfg.fps);
    if (!dev.request_and_mmap(cfg.bufs)) {
        return 1;
    }
    const size_t buf_count = dev.buffer_count();

    AsyncCsvWriter csv(cfg.run_id, cfg.source, 65536);
    if (!csv.open(cfg.csv_out)) {
        return 1;
    }

    std::ofstream pack_ofs;
    std::vector<char> pack_iobuf;
    std::atomic<bool> pack_io_error(false);
    std::atomic<uint64_t> pack_frames_written(0);
    if (save_pack) {
        pack_iobuf.resize(1024U * 1024U);
        pack_ofs.rdbuf()->pubsetbuf(pack_iobuf.data(),
                                    static_cast<std::streamsize>(pack_iobuf.size()));
        pack_ofs.open(cfg.pack_out.c_str(), std::ios::out | std::ios::trunc | std::ios::binary);
        if (!pack_ofs.is_open()) {
            std::cerr << "[PACK FATAL] cannot open " << cfg.pack_out << "\n";
            return 1;
        }
        uint8_t fh[sip::kPackFileHeaderBytes];
        sip::encode_pack_file_header(fh, dev.width(), dev.height(), dev.pixfmt());
        pack_ofs.write(reinterpret_cast<const char*>(fh),
                       static_cast<std::streamsize>(sizeof(fh)));
        if (!pack_ofs.good()) {
            std::cerr << "[PACK FATAL] failed writing file header\n";
            return 1;
        }
    }

    size_t slot_bytes = std::min(dev.max_buffer_length(), static_cast<size_t>(cfg.max_slot_bytes));
    if (!use_queue) slot_bytes = 0;
    BoundedFramePool pool(cfg.queue_cap, slot_bytes);

    std::atomic<uint64_t> consumed(0);
    std::atomic<uint64_t> queue_drop_oldest(0);
    std::atomic<uint64_t> shutdown_unconsumed(0);

    std::thread consumer;
    if (use_queue) {
        consumer = std::thread([&]() {
            sip::FrameRecord rec;
            std::vector<uint8_t> local_buf;
            uint32_t len = 0;
            bool do_save = false;
            local_buf.reserve(slot_bytes);
            while (pool.pop_wait(rec, local_buf, len, do_save)) {
                if (cfg.consumer_delay_ms > 0) {
                    sleep_ms(cfg.consumer_delay_ms);
                }
                if (save_pack && do_save && len > 0) {
                    uint32_t crc = sip::crc32_ieee(local_buf.data(), len);
                    uint8_t rh[sip::kPackRecHeaderBytes];
                    sip::encode_pack_rec_header(
                        rh, rec.generation, rec.sequence, rec.v4l2_flags,
                        rec.bytes_used, rec.buf_length, rec.dq_ns, crc, rec.marker_ok);
                    pack_ofs.write(reinterpret_cast<const char*>(rh),
                                   static_cast<std::streamsize>(sizeof(rh)));
                    pack_ofs.write(reinterpret_cast<const char*>(local_buf.data()),
                                   static_cast<std::streamsize>(len));
                    if (!pack_ofs.good()) {
                        pack_io_error = true;
                    } else {
                        pack_frames_written.fetch_add(1);
                    }
                }
                rec.publish_ns = now_mono_ns();
                csv.push(rec);
                consumed.fetch_add(1);
            }
        });
    }

    if (!dev.start_streaming()) {
        pool.request_stop();
        if (consumer.joinable()) consumer.join();
        return 1;
    }

    struct rusage ru0;
    getrusage(RUSAGE_SELF, &ru0);
    uint64_t t_start_ns = now_mono_ns();
    uint64_t t_end_ns = (cfg.duration_s > 0.0)
                            ? t_start_ns + static_cast<uint64_t>(cfg.duration_s * 1e9)
                            : 0;

    uint64_t raw_dequeued = 0;
    uint64_t driver_seq_missing = 0;
    uint64_t driver_seq_resets = 0;
    uint32_t max_seq_jump = 1;
    uint64_t v4l2_error_flags = 0;
    uint64_t bytes_overflow = 0;
    uint64_t marker_bad_soi = 0;
    uint64_t marker_bad_eoi = 0;
    uint64_t bad_yuyv_size = 0;
    uint64_t poll_timeouts_total = 0;
    uint64_t consecutive_timeouts = 0;
    uint64_t dqbuf_errors = 0;
    uint64_t qbuf_errors = 0;
    uint64_t poll_fatal_errors = 0;
    uint32_t last_seq = 0;
    uint32_t last_flags = 0;
    bool have_seq = false;

    std::string exit_reason = "completed";
    int exit_code = 0;

    while (g_signal_num == 0) {
        if (cfg.max_frames > 0 && raw_dequeued >= cfg.max_frames) {
            break;
        }
        uint64_t now_ns = now_mono_ns();
        if (t_end_ns > 0 && now_ns >= t_end_ns) {
            break;
        }

        int timeout_ms = (raw_dequeued == 0) ? 3000 : 1200;
        if (t_end_ns > 0) {
            uint64_t remain_ms = (t_end_ns > now_ns) ? ((t_end_ns - now_ns) / 1000000ULL) : 1ULL;
            int bounded = static_cast<int>(std::min<uint64_t>(static_cast<uint64_t>(timeout_ms), remain_ms + 100ULL));
            timeout_ms = std::max(1, bounded);
        }

        PollStatus ps = dev.poll_frame(timeout_ms);
        if (ps == PollStatus::INTERRUPTED) {
            continue;
        }
        if (ps == PollStatus::TIMEOUT) {
            ++poll_timeouts_total;
            ++consecutive_timeouts;
            std::cerr << "[W01 WARN] poll timeout " << consecutive_timeouts
                      << "/" << cfg.max_timeouts << "\n";
            if (consecutive_timeouts >= cfg.max_timeouts) {
                std::cerr << "[W01 FATAL] reached max consecutive poll timeouts\n";
                exit_reason = "poll_timeout_fatal";
                exit_code = 3;
                break;
            }
            continue;
        }
        if (ps == PollStatus::FATAL_ERROR) {
            ++poll_fatal_errors;
            exit_reason = "poll_fatal_error";
            exit_code = 4;
            break;
        }
        consecutive_timeouts = 0;

        RawFrame f;
        DqStatus ds = dev.dequeue_frame(f);
        if (ds == DqStatus::AGAIN) {
            continue;
        }
        if (ds == DqStatus::ERROR) {
            ++dqbuf_errors;
            exit_reason = "dqbuf_error";
            exit_code = 4;
            break;
        }

        last_flags = f.v4l2_flags;
        uint32_t seq_delta = 1;
        uint8_t seq_reset = 0;
        if (have_seq) {
            if (f.sequence <= last_seq) {
                seq_reset = 1;
                seq_delta = 1;
                ++driver_seq_resets;
            } else {
                seq_delta = f.sequence - last_seq;
                if (seq_delta > 1) {
                    driver_seq_missing += static_cast<uint64_t>(seq_delta - 1);
                    if (seq_delta > max_seq_jump) max_seq_jump = seq_delta;
                }
            }
        } else {
            have_seq = true;
        }
        last_seq = f.sequence;

        uint8_t marker_ok = 1;
        sip::DropReason reason = sip::DropReason::NONE;
        validate_frame(f, dev.pixfmt(), dev.height(), dev.stride(), dev.width(), marker_ok, reason);
        switch (reason) {
            case sip::DropReason::V4L2_ERROR_FLAG: ++v4l2_error_flags; break;
            case sip::DropReason::BYTES_OVERFLOW: ++bytes_overflow; break;
            case sip::DropReason::BAD_JPEG_SOI: ++marker_bad_soi; break;
            case sip::DropReason::BAD_JPEG_EOI: ++marker_bad_eoi; break;
            case sip::DropReason::BAD_YUYV_SIZE: ++bad_yuyv_size; break;
            default: break;
        }

        uint64_t ordinal = raw_dequeued;
        ++raw_dequeued;

        sip::FrameRecord rec;
        std::memset(&rec, 0, sizeof(rec));
        rec.generation = cfg.generation;
        rec.sequence = f.sequence;
        rec.buf_index = f.buffer_index;
        rec.buf_length = f.buf_length;
        rec.bytes_used = f.bytes_used;
        rec.v4l2_flags = f.v4l2_flags;
        rec.seq_delta = seq_delta;
        rec.seq_reset = seq_reset;
        rec.driver_ns = f.driver_ns;
        rec.dq_ns = f.dq_ns;
        rec.marker_ok = marker_ok;
        rec.drop_reason = static_cast<uint8_t>(reason);
        rec.consumer_delay_ms = cfg.consumer_delay_ms;

        if (use_queue) {
            uint32_t copy_bytes = (reason == sip::DropReason::BYTES_OVERFLOW)
                                      ? 0U
                                      : f.bytes_used;
            bool do_save = (save_pack && (ordinal % cfg.save_every == 0) &&
                            reason != sip::DropReason::BYTES_OVERFLOW);
            sip::FrameRecord evicted;
            if (pool.push_drop_oldest(rec, f.data, copy_bytes, do_save, evicted)) {
                csv.push(evicted);
                queue_drop_oldest.fetch_add(1);
            }
        } else {
            rec.queue_depth = 0;
            rec.publish_ns = now_mono_ns();
            csv.push(rec);
            consumed.fetch_add(1);
        }

        if (cfg.inline_delay_ms > 0) {
            sleep_ms(cfg.inline_delay_ms);
        }

        if (!dev.requeue_frame(f.buffer_index)) {
            ++qbuf_errors;
            exit_reason = "qbuf_error";
            exit_code = 4;
            break;
        }
    }

    uint64_t t_cap_end_ns = now_mono_ns();
    struct rusage ru1;
    getrusage(RUSAGE_SELF, &ru1);
    ProcStatus st_during = read_proc_status();

    dev.stop_streaming();
    dev.close_device();

    if (use_queue) {
        if (cfg.drain_on_stop) {
            std::vector<sip::FrameRecord> rem;
            pool.drain_remaining(rem);
            for (size_t i = 0; i < rem.size(); ++i) {
                csv.push(rem[i]);
            }
            shutdown_unconsumed.store(static_cast<uint64_t>(rem.size()));
        }
        pool.request_stop();
        if (consumer.joinable()) consumer.join();
    }

    if (save_pack && pack_ofs.is_open()) {
        pack_ofs.flush();
        if (!pack_ofs.good()) pack_io_error = true;
        pack_ofs.close();
    }

    csv.stop_and_close();
    ProcStatus st_after = read_proc_status();

    if (exit_code == 0 && g_signal_num != 0 && !cfg.allow_short) {
        exit_reason = (g_signal_num == SIGINT) ? "sigint_early" : "sigterm_early";
        exit_code = 128 + static_cast<int>(g_signal_num);
    }
    if (exit_code == 0 && (pack_io_error.load() || csv.io_error())) {
        exit_reason = "io_write_error";
        exit_code = 4;
    }
    if (exit_code == 0 && raw_dequeued < cfg.min_frames) {
        exit_reason = "below_min_frames";
        exit_code = 5;
    }
    if (exit_code == 0 && csv.dropped() > 0) {
        exit_reason = "logger_dropped";
        exit_code = 5;
    }
    const uint64_t accounted = consumed.load() + queue_drop_oldest.load() + shutdown_unconsumed.load();
    if (exit_code == 0 && (accounted != raw_dequeued || csv.rows_written() != raw_dequeued)) {
        exit_reason = "accounting_mismatch";
        exit_code = 5;
    }

    double wall_s = static_cast<double>(t_cap_end_ns - t_start_ns) / 1e9;
    double proc_utime = timeval_to_sec(ru1.ru_utime) - timeval_to_sec(ru0.ru_utime);
    double proc_stime = timeval_to_sec(ru1.ru_stime) - timeval_to_sec(ru0.ru_stime);
    double proc_cpu_pct = (wall_s > 0.0) ? (100.0 * (proc_utime + proc_stime) / wall_s) : 0.0;

    std::ostringstream js;
    js << std::fixed << std::setprecision(4)
       << "{\n"
       << "  \"run_id\": \"" << json_escape(cfg.run_id) << "\",\n"
       << "  \"source\": \"" << json_escape(cfg.source) << "\",\n"
       << "  \"dev\": \"" << json_escape(cfg.dev) << "\",\n"
       << "  \"driver\": \"" << json_escape(dev.driver()) << "\",\n"
       << "  \"card\": \"" << json_escape(dev.card()) << "\",\n"
       << "  \"bus_info\": \"" << json_escape(dev.bus_info()) << "\",\n"
       << "  \"mode\": \"" << (use_queue ? "bounded_queue" : "direct_zero_copy") << "\",\n"
       << "  \"act_fmt\": \"" << sip::fourcc_to_string(dev.pixfmt()) << "\",\n"
       << "  \"act_width\": " << dev.width() << ",\n"
       << "  \"act_height\": " << dev.height() << ",\n"
       << "  \"act_stride\": " << dev.stride() << ",\n"
       << "  \"act_sizeimage\": " << dev.sizeimage() << ",\n"
       << "  \"neg_fps\": " << dev.neg_fps() << ",\n"
       << "  \"buf_count\": " << buf_count << ",\n"
       << "  \"queue_cap\": " << (use_queue ? cfg.queue_cap : 0U) << ",\n"
       << "  \"queue_max_depth\": " << (use_queue ? pool.max_depth() : 0U) << ",\n"
       << "  \"save_every\": " << (save_pack ? cfg.save_every : 0U) << ",\n"
       << "  \"consumer_delay_ms\": " << cfg.consumer_delay_ms << ",\n"
       << "  \"inline_delay_ms\": " << cfg.inline_delay_ms << ",\n"
       << "  \"clock_id_last\": \"" << sip::clock_id_from_v4l2_flags(last_flags) << "\",\n"
       << "  \"stamp_kind_last\": \"" << sip::stamp_kind_from_v4l2_flags(last_flags) << "\",\n"
       << "  \"v4l2_flags_last\": \"0x" << std::hex << last_flags << std::dec << "\",\n"
       << "  \"wall_sec\": " << wall_s << ",\n"
       << "  \"raw_dequeued\": " << raw_dequeued << ",\n"
       << "  \"consumed\": " << consumed.load() << ",\n"
       << "  \"queue_drop_oldest\": " << queue_drop_oldest.load() << ",\n"
       << "  \"shutdown_unconsumed\": " << shutdown_unconsumed.load() << ",\n"
       << "  \"csv_rows_written\": " << csv.rows_written() << ",\n"
       << "  \"logger_dropped\": " << csv.dropped() << ",\n"
       << "  \"pack_frames_written\": " << pack_frames_written.load() << ",\n"
       << "  \"driver_seq_missing\": " << driver_seq_missing << ",\n"
       << "  \"driver_seq_resets\": " << driver_seq_resets << ",\n"
       << "  \"max_seq_jump\": " << max_seq_jump << ",\n"
       << "  \"v4l2_error_flags\": " << v4l2_error_flags << ",\n"
       << "  \"bytes_overflow\": " << bytes_overflow << ",\n"
       << "  \"marker_bad_soi\": " << marker_bad_soi << ",\n"
       << "  \"marker_bad_eoi\": " << marker_bad_eoi << ",\n"
       << "  \"bad_yuyv_size\": " << bad_yuyv_size << ",\n"
       << "  \"poll_timeouts\": " << poll_timeouts_total << ",\n"
       << "  \"poll_fatal_errors\": " << poll_fatal_errors << ",\n"
       << "  \"dqbuf_errors\": " << dqbuf_errors << ",\n"
       << "  \"qbuf_errors\": " << qbuf_errors << ",\n"
       << "  \"pack_io_error\": " << (pack_io_error.load() ? "true" : "false") << ",\n"
       << "  \"csv_io_error\": " << (csv.io_error() ? "true" : "false") << ",\n"
       << "  \"proc_cpu_pct\": " << std::setprecision(2) << proc_cpu_pct << ",\n"
       << "  \"rss_before_kb\": " << st_before.vm_rss_kb << ",\n"
       << "  \"rss_during_kb\": " << st_during.vm_rss_kb << ",\n"
       << "  \"vm_hwm_kb\": " << st_during.vm_hwm_kb << ",\n"
       << "  \"rss_after_kb\": " << st_after.vm_rss_kb << ",\n"
       << "  \"fd_before\": " << st_before.fd_count << ",\n"
       << "  \"fd_during\": " << st_during.fd_count << ",\n"
       << "  \"fd_after\": " << st_after.fd_count << ",\n"
       << "  \"exit_reason\": \"" << exit_reason << "\",\n"
       << "  \"exit_code\": " << exit_code << "\n"
       << "}\n";

    std::string json_str = js.str();
    if (!cfg.summary_json.empty()) {
        std::ofstream jfs(cfg.summary_json.c_str(), std::ios::out | std::ios::trunc);
        if (jfs.is_open()) {
            jfs << json_str;
            jfs.close();
        } else {
            std::cerr << "[WARN] cannot write summary JSON: " << cfg.summary_json << "\n";
        }
    }
    std::cout << json_str;
    return exit_code;
}
