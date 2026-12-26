#ifndef STEREO_IMU_PERCEPTION_V4L2_BUFFER_MANAGER_HPP
#define STEREO_IMU_PERCEPTION_V4L2_BUFFER_MANAGER_HPP

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <memory>
#include <mutex>
#include <poll.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <utility>
#include <vector>

namespace sip {

// Thin OS/V4L2 syscall seam enabling deterministic CPU-only unit tests
// (timeouts, errors, double-QBUF detection, stale-generation isolation).
struct IV4l2Ops {
    virtual ~IV4l2Ops() {}
    virtual int open_fd(const char* path, int flags) = 0;
    virtual int close_fd(int fd) = 0;
    virtual int ioctl_call(int fd, unsigned long req, void* arg) = 0;
    virtual int poll_call(struct pollfd* fds, nfds_t nfds, int timeout_ms) = 0;
    virtual void* mmap_call(void* addr, size_t len, int prot, int flags, int fd, off_t off) = 0;
    virtual int munmap_call(void* addr, size_t len) = 0;
    virtual uint64_t now_mono_ns() = 0;
};

class RealV4l2Ops : public IV4l2Ops {
public:
    int open_fd(const char* path, int flags) override { return ::open(path, flags, 0); }
    int close_fd(int fd) override { return ::close(fd); }
    int ioctl_call(int fd, unsigned long req, void* arg) override {
        int r;
        do {
            r = ::ioctl(fd, req, arg);
        } while (r == -1 && errno == EINTR);
        return r;
    }
    int poll_call(struct pollfd* fds, nfds_t nfds, int timeout_ms) override {
        return ::poll(fds, nfds, timeout_ms);
    }
    void* mmap_call(void* addr, size_t len, int prot, int flags, int fd, off_t off) override {
        return ::mmap(addr, len, prot, flags, fd, off);
    }
    int munmap_call(void* addr, size_t len) override { return ::munmap(addr, len); }
    uint64_t now_mono_ns() override {
        struct timespec ts;
        if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
        return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
               static_cast<uint64_t>(ts.tv_nsec);
    }
};

// Move-only RAII file descriptor wrapper.
class OwnedFd {
public:
    explicit OwnedFd(IV4l2Ops* ops = NULL, int fd = -1) : ops_(ops), fd_(fd) {}
    ~OwnedFd() { reset(); }

    OwnedFd(const OwnedFd&) = delete;
    OwnedFd& operator=(const OwnedFd&) = delete;

    OwnedFd(OwnedFd&& other) noexcept : ops_(other.ops_), fd_(other.fd_) {
        other.fd_ = -1;
    }
    OwnedFd& operator=(OwnedFd&& other) noexcept {
        if (this != &other) {
            reset();
            ops_ = other.ops_;
            fd_ = other.fd_;
            other.fd_ = -1;
        }
        return *this;
    }

    int get() const { return fd_; }
    bool valid() const { return fd_ >= 0; }

    void reset(int new_fd = -1) {
        if (fd_ >= 0 && ops_ != NULL) {
            ops_->close_fd(fd_);
        }
        fd_ = new_fd;
    }

    int release() {
        int old = fd_;
        fd_ = -1;
        return old;
    }

private:
    IV4l2Ops* ops_;
    int fd_;
};

// Move-only RAII mmap mapping wrapper.
class MmapRegion {
public:
    MmapRegion() : ops_(NULL), ptr_(NULL), len_(0) {}
    MmapRegion(IV4l2Ops* ops, void* ptr, size_t len) : ops_(ops), ptr_(ptr), len_(len) {}
    ~MmapRegion() { reset(); }

    MmapRegion(const MmapRegion&) = delete;
    MmapRegion& operator=(const MmapRegion&) = delete;

    MmapRegion(MmapRegion&& other) noexcept
        : ops_(other.ops_), ptr_(other.ptr_), len_(other.len_) {
        other.ptr_ = NULL;
        other.len_ = 0;
    }
    MmapRegion& operator=(MmapRegion&& other) noexcept {
        if (this != &other) {
            reset();
            ops_ = other.ops_;
            ptr_ = other.ptr_;
            len_ = other.len_;
            other.ptr_ = NULL;
            other.len_ = 0;
        }
        return *this;
    }

    void reset() {
        if (ptr_ != NULL && ops_ != NULL) {
            ops_->munmap_call(ptr_, len_);
        }
        ptr_ = NULL;
        len_ = 0;
    }

    void* data() const { return ptr_; }
    size_t size() const { return len_; }
    bool valid() const { return ptr_ != NULL; }

private:
    IV4l2Ops* ops_;
    void* ptr_;
    size_t len_;
};

enum class LeaseStatus {
    OK,
    TIMEOUT,
    AGAIN,
    IN_FLIGHT_LIMIT,
    NOT_STREAMING,
    BYTES_OVERFLOW,
    FATAL_ERROR
};

enum class BufferState {
    FREE_UNQUEUED,
    DRIVER,
    APP_LEASED
};

struct FrameMeta {
    uint32_t index = 0;
    uint32_t generation = 0;
    uint32_t sequence = 0;
    uint32_t v4l2_flags = 0;
    uint32_t bytes_used = 0;
    uint32_t buf_length = 0;
    uint64_t driver_ns = 0;
    uint64_t dq_ns = 0;
};

namespace detail {

struct BufferSlot {
    MmapRegion region;
    BufferState state;
    uint32_t lease_generation;

    BufferSlot() : state(BufferState::FREE_UNQUEUED), lease_generation(0) {}
};

// Shared lifetime state owned by both BufferManager and every live FrameLease.
// Guarantees that a lingering FrameLease released after stop_streaming() or
// ~BufferManager() NEVER touches dangling memory or QBUFs into a new stream.
struct SharedPoolState {
    IV4l2Ops* ops;
    std::mutex mu;
    int fd;
    bool streaming;
    uint32_t generation;
    size_t in_flight;
    size_t max_in_flight;
    uint64_t requeue_count;
    uint64_t stale_drop_count;
    uint64_t requeue_errors;
    std::vector<BufferSlot> slots;

    explicit SharedPoolState(IV4l2Ops* o)
        : ops(o),
          fd(-1),
          streaming(false),
          generation(0),
          in_flight(0),
          max_in_flight(0),
          requeue_count(0),
          stale_drop_count(0),
          requeue_errors(0) {}

    bool requeue_locked(uint32_t index, uint32_t lease_gen) {
        if (index >= slots.size()) return false;
        BufferSlot& slot = slots[index];
        if (!streaming || fd < 0 || lease_gen != generation ||
            slot.state != BufferState::APP_LEASED || slot.lease_generation != lease_gen) {
            ++stale_drop_count;
            return false;
        }
        struct v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = index;
        if (in_flight > 0) --in_flight;
        if (ops->ioctl_call(fd, VIDIOC_QBUF, &buf) < 0) {
            slot.state = BufferState::FREE_UNQUEUED;
            ++requeue_errors;
            return false;
        }
        slot.state = BufferState::DRIVER;
        ++requeue_count;
        return true;
    }
};

struct LeaseControl {
    std::shared_ptr<SharedPoolState> pool;
    const uint8_t* ptr;
    FrameMeta meta;

    LeaseControl(std::shared_ptr<SharedPoolState> p, const uint8_t* data, const FrameMeta& m)
        : pool(std::move(p)), ptr(data), meta(m) {}

    ~LeaseControl() {
        if (pool) {
            std::lock_guard<std::mutex> lk(pool->mu);
            pool->requeue_locked(meta.index, meta.generation);
        }
    }
};

} // namespace detail

// Copyable, movable RAII handle to a single dequeued MMAP buffer.
// VIDIOC_QBUF runs exactly once, when the LAST FrameLease sharing this frame
// is released or destroyed. Calling release() twice is a safe no-op.
class FrameLease {
public:
    FrameLease() {}

    bool valid() const { return static_cast<bool>(ctrl_); }
    const uint8_t* data() const { return ctrl_ ? ctrl_->ptr : NULL; }
    const FrameMeta& meta() const { return ctrl_->meta; }
    long use_count() const { return ctrl_ ? ctrl_.use_count() : 0; }

    void release() { ctrl_.reset(); }

private:
    friend class BufferManager;
    explicit FrameLease(std::shared_ptr<detail::LeaseControl> c) : ctrl_(std::move(c)) {}
    std::shared_ptr<detail::LeaseControl> ctrl_;
};

// Move-only RAII manager owning V4L2 fd, MMAP regions, streaming state, and
// generation-tagged FrameLease recycling. Safe to restart after normal exit,
// timeout, or exception unwinding.
class BufferManager {
public:
    explicit BufferManager(IV4l2Ops* ops)
        : ops_(ops),
          fd_(ops),
          state_(std::make_shared<detail::SharedPoolState>(ops)),
          width_(0),
          height_(0),
          pixfmt_(0) {}

    ~BufferManager() { close(); }

    BufferManager(const BufferManager&) = delete;
    BufferManager& operator=(const BufferManager&) = delete;

    BufferManager(BufferManager&& other) noexcept
        : ops_(other.ops_),
          fd_(std::move(other.fd_)),
          state_(std::move(other.state_)),
          width_(other.width_),
          height_(other.height_),
          pixfmt_(other.pixfmt_) {
        other.width_ = 0;
        other.height_ = 0;
        other.pixfmt_ = 0;
    }

    BufferManager& operator=(BufferManager&& other) noexcept {
        if (this != &other) {
            close();
            ops_ = other.ops_;
            fd_ = std::move(other.fd_);
            state_ = std::move(other.state_);
            width_ = other.width_;
            height_ = other.height_;
            pixfmt_ = other.pixfmt_;
            other.width_ = 0;
            other.height_ = 0;
            other.pixfmt_ = 0;
        }
        return *this;
    }

    bool open(const std::string& path) {
        close();
        if (!state_) state_ = std::make_shared<detail::SharedPoolState>(ops_);
        int raw_fd = ops_->open_fd(path.c_str(), O_RDWR | O_NONBLOCK);
        if (raw_fd < 0) return false;
        fd_.reset(raw_fd);

        struct v4l2_capability cap;
        std::memset(&cap, 0, sizeof(cap));
        if (ops_->ioctl_call(fd_.get(), VIDIOC_QUERYCAP, &cap) < 0) {
            close();
            return false;
        }
        uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS)
                            ? cap.device_caps
                            : cap.capabilities;
        if (!(caps & V4L2_CAP_VIDEO_CAPTURE) || !(caps & V4L2_CAP_STREAMING)) {
            close();
            return false;
        }
        std::lock_guard<std::mutex> lk(state_->mu);
        state_->fd = fd_.get();
        return true;
    }

    bool set_format(uint32_t w, uint32_t h, uint32_t pixfmt) {
        if (!fd_.valid()) return false;
        struct v4l2_format cur;
        std::memset(&cur, 0, sizeof(cur));
        cur.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (ops_->ioctl_call(fd_.get(), VIDIOC_G_FMT, &cur) == 0 &&
            cur.fmt.pix.width == w && cur.fmt.pix.height == h &&
            cur.fmt.pix.pixelformat == pixfmt) {
            width_ = cur.fmt.pix.width;
            height_ = cur.fmt.pix.height;
            pixfmt_ = cur.fmt.pix.pixelformat;
            return true;
        }
        struct v4l2_format fmt;
        std::memset(&fmt, 0, sizeof(fmt));
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = w;
        fmt.fmt.pix.height = h;
        fmt.fmt.pix.pixelformat = pixfmt;
        fmt.fmt.pix.field = V4L2_FIELD_NONE;
        if (ops_->ioctl_call(fd_.get(), VIDIOC_S_FMT, &fmt) < 0) return false;
        width_ = fmt.fmt.pix.width;
        height_ = fmt.fmt.pix.height;
        pixfmt_ = fmt.fmt.pix.pixelformat;
        return true;
    }

    bool request_buffers(uint32_t count, size_t max_in_flight = 0) {
        if (!fd_.valid()) return false;
        struct v4l2_requestbuffers req;
        std::memset(&req, 0, sizeof(req));
        req.count = count;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        if (ops_->ioctl_call(fd_.get(), VIDIOC_REQBUFS, &req) < 0 || req.count < 2) {
            return false;
        }

        std::lock_guard<std::mutex> lk(state_->mu);
        state_->slots.clear();
        state_->slots.resize(req.count);
        for (uint32_t i = 0; i < req.count; ++i) {
            struct v4l2_buffer buf;
            std::memset(&buf, 0, sizeof(buf));
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = i;
            if (ops_->ioctl_call(fd_.get(), VIDIOC_QUERYBUF, &buf) < 0) {
                state_->slots.clear();
                return false;
            }
            void* p = ops_->mmap_call(NULL, buf.length, PROT_READ | PROT_WRITE,
                                      MAP_SHARED, fd_.get(), static_cast<off_t>(buf.m.offset));
            if (p == MAP_FAILED) {
                state_->slots.clear();
                return false;
            }
            state_->slots[i].region = MmapRegion(ops_, p, buf.length);
            state_->slots[i].state = BufferState::FREE_UNQUEUED;
            state_->slots[i].lease_generation = 0;
        }
        state_->in_flight = 0;
        state_->max_in_flight = (max_in_flight > 0 && max_in_flight <= req.count)
                                    ? max_in_flight
                                    : req.count;
        return true;
    }

    bool start_streaming() {
        if (!fd_.valid()) return false;
        std::lock_guard<std::mutex> lk(state_->mu);
        if (state_->slots.empty() || state_->streaming) return false;

        ++state_->generation;
        state_->in_flight = 0;
        for (size_t i = 0; i < state_->slots.size(); ++i) {
            struct v4l2_buffer buf;
            std::memset(&buf, 0, sizeof(buf));
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = static_cast<uint32_t>(i);
            if (ops_->ioctl_call(fd_.get(), VIDIOC_QBUF, &buf) < 0) {
                return false;
            }
            state_->slots[i].state = BufferState::DRIVER;
        }
        enum v4l2_buf_type btype = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (ops_->ioctl_call(fd_.get(), VIDIOC_STREAMON, &btype) < 0) {
            return false;
        }
        state_->streaming = true;
        return true;
    }

    LeaseStatus dequeue_lease(int timeout_ms, FrameLease& out_lease) {
        out_lease.release();
        if (!fd_.valid() || !state_) return LeaseStatus::NOT_STREAMING;
        {
            std::lock_guard<std::mutex> lk(state_->mu);
            if (!state_->streaming) return LeaseStatus::NOT_STREAMING;
            if (state_->in_flight >= state_->max_in_flight) {
                return LeaseStatus::IN_FLIGHT_LIMIT;
            }
        }

        struct pollfd pfd;
        pfd.fd = fd_.get();
        pfd.events = POLLIN | POLLPRI;
        pfd.revents = 0;
        int pr = ops_->poll_call(&pfd, 1, timeout_ms);
        if (pr < 0) {
            return (errno == EINTR) ? LeaseStatus::AGAIN : LeaseStatus::FATAL_ERROR;
        }
        if (pr == 0) return LeaseStatus::TIMEOUT;
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) return LeaseStatus::FATAL_ERROR;
        if (!(pfd.revents & POLLIN)) return LeaseStatus::TIMEOUT;

        struct v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        if (ops_->ioctl_call(fd_.get(), VIDIOC_DQBUF, &buf) < 0) {
            return (errno == EAGAIN) ? LeaseStatus::AGAIN : LeaseStatus::FATAL_ERROR;
        }
        uint64_t dq_ns = ops_->now_mono_ns();

        std::lock_guard<std::mutex> lk(state_->mu);
        if (!state_->streaming || buf.index >= state_->slots.size()) {
            return LeaseStatus::FATAL_ERROR;
        }
        detail::BufferSlot& slot = state_->slots[buf.index];
        if (slot.state != BufferState::DRIVER) {
            return LeaseStatus::FATAL_ERROR;
        }

        slot.state = BufferState::APP_LEASED;
        slot.lease_generation = state_->generation;
        ++state_->in_flight;

        // Guard against driver reporting bytesused > mmap length: requeue immediately
        // without handing out an out-of-bounds buffer pointer.
        if (buf.bytesused > slot.region.size()) {
            state_->requeue_locked(buf.index, state_->generation);
            return LeaseStatus::BYTES_OVERFLOW;
        }

        FrameMeta meta;
        meta.index = buf.index;
        meta.generation = state_->generation;
        meta.sequence = buf.sequence;
        meta.v4l2_flags = buf.flags;
        meta.bytes_used = buf.bytesused;
        meta.buf_length = static_cast<uint32_t>(slot.region.size());
        meta.driver_ns = static_cast<uint64_t>(buf.timestamp.tv_sec) * 1000000000ULL +
                         static_cast<uint64_t>(buf.timestamp.tv_usec) * 1000ULL;
        meta.dq_ns = dq_ns;

        auto ctrl = std::make_shared<detail::LeaseControl>(
            state_, static_cast<const uint8_t*>(slot.region.data()), meta);
        out_lease = FrameLease(ctrl);
        return LeaseStatus::OK;
    }

    bool stop_streaming() {
        if (!state_) return true;
        std::lock_guard<std::mutex> lk(state_->mu);
        if (!state_->streaming) return true;
        state_->streaming = false;
        ++state_->generation;
        state_->in_flight = 0;
        enum v4l2_buf_type btype = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        int r = (fd_.valid()) ? ops_->ioctl_call(fd_.get(), VIDIOC_STREAMOFF, &btype) : 0;
        for (size_t i = 0; i < state_->slots.size(); ++i) {
            state_->slots[i].state = BufferState::FREE_UNQUEUED;
        }
        return (r == 0);
    }

    void close() {
        stop_streaming();
        if (state_) {
            std::lock_guard<std::mutex> lk(state_->mu);
            state_->slots.clear();
            state_->fd = -1;
            state_->in_flight = 0;
        }
        if (fd_.valid()) {
            struct v4l2_requestbuffers req;
            std::memset(&req, 0, sizeof(req));
            req.count = 0;
            req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            req.memory = V4L2_MEMORY_MMAP;
            ops_->ioctl_call(fd_.get(), VIDIOC_REQBUFS, &req);
            fd_.reset();
        }
        width_ = 0;
        height_ = 0;
        pixfmt_ = 0;
    }

    bool is_open() const { return fd_.valid(); }
    uint32_t width() const { return width_; }
    uint32_t height() const { return height_; }
    uint32_t pixfmt() const { return pixfmt_; }
    uint32_t generation() const {
        if (!state_) return 0;
        std::lock_guard<std::mutex> lk(state_->mu);
        return state_->generation;
    }
    size_t in_flight() const {
        if (!state_) return 0;
        std::lock_guard<std::mutex> lk(state_->mu);
        return state_->in_flight;
    }
    uint64_t requeue_count() const {
        if (!state_) return 0;
        std::lock_guard<std::mutex> lk(state_->mu);
        return state_->requeue_count;
    }
    uint64_t stale_drop_count() const {
        if (!state_) return 0;
        std::lock_guard<std::mutex> lk(state_->mu);
        return state_->stale_drop_count;
    }
    uint64_t requeue_errors() const {
        if (!state_) return 0;
        std::lock_guard<std::mutex> lk(state_->mu);
        return state_->requeue_errors;
    }

private:
    IV4l2Ops* ops_;
    OwnedFd fd_;
    std::shared_ptr<detail::SharedPoolState> state_;
    uint32_t width_;
    uint32_t height_;
    uint32_t pixfmt_;
};

} // namespace sip

#endif // STEREO_IMU_PERCEPTION_V4L2_BUFFER_MANAGER_HPP
