#include "v4l2_buffer_manager.hpp"

#include <cstdlib>
#include <cstring>
#include <deque>
#include <iostream>
#include <stdexcept>
#include <vector>

#define REQUIRE(cond)                                                              \
    do {                                                                           \
        if (!(cond)) {                                                             \
            std::cerr << "[FAIL] line " << __LINE__ << ": " #cond << "\n";         \
            std::exit(1);                                                          \
        }                                                                          \
    } while (0)

namespace {

class FakeV4l2Ops : public sip::IV4l2Ops {
public:
    struct Buf {
        std::vector<uint8_t> mem;
        bool queued = false;
        bool mapped = false;
        uint32_t bytes_used = 128;
        uint32_t seq = 0;
    };

    int next_fd = 10;
    int open_count = 0;
    int close_count = 0;
    int active_fds = 0;
    int active_mmaps = 0;
    int qbuf_calls = 0;
    int dqbuf_calls = 0;
    int double_qbufs = 0;
    int double_closes = 0;
    int double_munmaps = 0;
    int streamon_calls = 0;
    int streamoff_calls = 0;
    int reqbufs_zero_calls = 0;
    bool streaming = false;
    bool inject_timeout = false;
    bool inject_overflow = false;
    uint32_t next_seq = 0;
    uint64_t fake_clock_ns = 1000000000ULL;

    std::vector<Buf> bufs;
    std::deque<uint32_t> driver_q;
    std::vector<int> open_fds;

    int open_fd(const char*, int) override {
        int fd = next_fd++;
        ++open_count;
        ++active_fds;
        open_fds.push_back(fd);
        return fd;
    }

    int close_fd(int fd) override {
        bool found = false;
        for (size_t i = 0; i < open_fds.size(); ++i) {
            if (open_fds[i] == fd) {
                open_fds.erase(open_fds.begin() + static_cast<long>(i));
                found = true;
                break;
            }
        }
        if (!found) {
            ++double_closes;
            return -1;
        }
        ++close_count;
        --active_fds;
        return 0;
    }

    int ioctl_call(int, unsigned long req, void* arg) override {
        switch (req) {
            case VIDIOC_QUERYCAP: {
                auto* cap = static_cast<struct v4l2_capability*>(arg);
                cap->capabilities = V4L2_CAP_DEVICE_CAPS | V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
                cap->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
                return 0;
            }
            case VIDIOC_G_FMT:
            case VIDIOC_S_FMT: {
                auto* fmt = static_cast<struct v4l2_format*>(arg);
                if (req == VIDIOC_G_FMT) {
                    fmt->fmt.pix.width = 640;
                    fmt->fmt.pix.height = 480;
                    fmt->fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
                }
                return 0;
            }
            case VIDIOC_REQBUFS: {
                auto* r = static_cast<struct v4l2_requestbuffers*>(arg);
                if (r->count == 0) {
                    ++reqbufs_zero_calls;
                    bufs.clear();
                    driver_q.clear();
                    return 0;
                }
                bufs.clear();
                bufs.resize(r->count);
                driver_q.clear();
                for (uint32_t i = 0; i < r->count; ++i) {
                    bufs[i].mem.assign(4096, static_cast<uint8_t>(i + 1));
                }
                return 0;
            }
            case VIDIOC_QUERYBUF: {
                auto* b = static_cast<struct v4l2_buffer*>(arg);
                if (b->index >= bufs.size()) return -1;
                b->length = static_cast<uint32_t>(bufs[b->index].mem.size());
                b->m.offset = b->index * 4096U;
                return 0;
            }
            case VIDIOC_QBUF: {
                auto* b = static_cast<struct v4l2_buffer*>(arg);
                if (b->index >= bufs.size()) return -1;
                ++qbuf_calls;
                if (bufs[b->index].queued) {
                    ++double_qbufs;
                    return -1;
                }
                bufs[b->index].queued = true;
                driver_q.push_back(b->index);
                return 0;
            }
            case VIDIOC_STREAMON: {
                ++streamon_calls;
                streaming = true;
                next_seq = 0;
                return 0;
            }
            case VIDIOC_STREAMOFF: {
                ++streamoff_calls;
                streaming = false;
                for (size_t i = 0; i < bufs.size(); ++i) bufs[i].queued = false;
                driver_q.clear();
                return 0;
            }
            case VIDIOC_DQBUF: {
                if (!streaming || driver_q.empty()) {
                    errno = EAGAIN;
                    return -1;
                }
                uint32_t idx = driver_q.front();
                driver_q.pop_front();
                bufs[idx].queued = false;
                auto* b = static_cast<struct v4l2_buffer*>(arg);
                b->index = idx;
                b->sequence = next_seq++;
                b->bytesused = inject_overflow ? 9999U : 256U;
                b->flags = V4L2_BUF_FLAG_MAPPED | V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
                b->timestamp.tv_sec = static_cast<time_t>(fake_clock_ns / 1000000000ULL);
                b->timestamp.tv_usec = static_cast<suseconds_t>((fake_clock_ns % 1000000000ULL) / 1000ULL);
                ++dqbuf_calls;
                return 0;
            }
            default:
                return -1;
        }
    }

    int poll_call(struct pollfd* fds, nfds_t, int) override {
        if (inject_timeout) {
            fds[0].revents = 0;
            return 0;
        }
        if (driver_q.empty()) {
            fds[0].revents = 0;
            return 0;
        }
        fds[0].revents = POLLIN;
        return 1;
    }

    void* mmap_call(void*, size_t, int, int, int, off_t off) override {
        uint32_t idx = static_cast<uint32_t>(off / 4096);
        if (idx >= bufs.size()) return MAP_FAILED;
        bufs[idx].mapped = true;
        ++active_mmaps;
        return bufs[idx].mem.data();
    }

    int munmap_call(void* addr, size_t) override {
        for (size_t i = 0; i < bufs.size(); ++i) {
            if (bufs[i].mem.data() == addr) {
                if (!bufs[i].mapped) {
                    ++double_munmaps;
                    return -1;
                }
                bufs[i].mapped = false;
                --active_mmaps;
                return 0;
            }
        }
        ++double_munmaps;
        return -1;
    }

    uint64_t now_mono_ns() override {
        fake_clock_ns += 33000000ULL;
        return fake_clock_ns;
    }
};

void assert_clean(const FakeV4l2Ops& ops) {
    REQUIRE(ops.active_fds == 0);
    REQUIRE(ops.active_mmaps == 0);
    REQUIRE(ops.double_qbufs == 0);
    REQUIRE(ops.double_closes == 0);
    REQUIRE(ops.double_munmaps == 0);
}

void test_normal_and_restart() {
    FakeV4l2Ops ops;
    sip::BufferManager mgr(&ops);
    for (int round = 0; round < 2; ++round) {
        REQUIRE(mgr.open("/dev/fake0"));
        REQUIRE(mgr.set_format(640, 480, V4L2_PIX_FMT_MJPEG));
        REQUIRE(mgr.request_buffers(4));
        REQUIRE(mgr.start_streaming());

        for (int i = 0; i < 8; ++i) {
            sip::FrameLease lease;
            REQUIRE(mgr.dequeue_lease(100, lease) == sip::LeaseStatus::OK);
            REQUIRE(lease.valid());
            REQUIRE(lease.meta().sequence == static_cast<uint32_t>(i));
            REQUIRE(mgr.in_flight() == 1);
            lease.release();
            lease.release(); // idempotent double release
            REQUIRE(mgr.in_flight() == 0);
        }
        REQUIRE(mgr.stop_streaming());
        mgr.close();
    }
    REQUIRE(mgr.requeue_count() == 16);
    REQUIRE(mgr.stale_drop_count() == 0);
    REQUIRE(mgr.requeue_errors() == 0);
    assert_clean(ops);
    std::cout << "[PASS] test_normal_and_restart\n";
}

void test_multi_consumer_refcount() {
    FakeV4l2Ops ops;
    sip::BufferManager mgr(&ops);
    REQUIRE(mgr.open("/dev/fake0"));
    REQUIRE(mgr.request_buffers(4));
    REQUIRE(mgr.start_streaming());

    sip::FrameLease c1;
    REQUIRE(mgr.dequeue_lease(100, c1) == sip::LeaseStatus::OK);
    int q_before = ops.qbuf_calls;

    {
        sip::FrameLease c2 = c1;
        sip::FrameLease c3(std::move(c2));
        sip::FrameLease c4 = c3;
        REQUIRE(c1.use_count() == 3);
        c3.release();
        REQUIRE(ops.qbuf_calls == q_before); // still held by c1 and c4
        c4.release();
        REQUIRE(ops.qbuf_calls == q_before); // still held by c1
    }
    REQUIRE(ops.qbuf_calls == q_before); // still held by c1
    REQUIRE(mgr.in_flight() == 1);

    c1.release();
    REQUIRE(ops.qbuf_calls == q_before + 1); // requeued EXACTLY once by last consumer
    REQUIRE(mgr.in_flight() == 0);
    c1.release();
    REQUIRE(ops.qbuf_calls == q_before + 1); // no double QBUF

    mgr.close();
    assert_clean(ops);
    std::cout << "[PASS] test_multi_consumer_refcount\n";
}

void test_timeout_and_exception_restart() {
    FakeV4l2Ops ops;
    {
        sip::BufferManager mgr(&ops);
        REQUIRE(mgr.open("/dev/fake0"));
        REQUIRE(mgr.request_buffers(4));
        REQUIRE(mgr.start_streaming());

        ops.inject_timeout = true;
        sip::FrameLease l_to;
        REQUIRE(mgr.dequeue_lease(10, l_to) == sip::LeaseStatus::TIMEOUT);
        REQUIRE(!l_to.valid());
        ops.inject_timeout = false;

        bool caught = false;
        try {
            sip::FrameLease a, b;
            REQUIRE(mgr.dequeue_lease(100, a) == sip::LeaseStatus::OK);
            REQUIRE(mgr.dequeue_lease(100, b) == sip::LeaseStatus::OK);
            REQUIRE(mgr.in_flight() == 2);
            throw std::runtime_error("simulated consumer exception");
        } catch (const std::runtime_error&) {
            caught = true;
        }
        REQUIRE(caught);
        REQUIRE(mgr.in_flight() == 0); // stack unwinding returned both leases
    } // destructor calls STREAMOFF, munmap, REQBUFS(0), close
    assert_clean(ops);

    // Restart cleanly with a new BufferManager
    sip::BufferManager mgr2(&ops);
    REQUIRE(mgr2.open("/dev/fake0"));
    REQUIRE(mgr2.request_buffers(4));
    REQUIRE(mgr2.start_streaming());
    sip::FrameLease ok_l;
    REQUIRE(mgr2.dequeue_lease(100, ok_l) == sip::LeaseStatus::OK);
    ok_l.release();
    mgr2.close();
    assert_clean(ops);
    std::cout << "[PASS] test_timeout_and_exception_restart\n";
}

void test_lingering_lease_after_stop_and_destroy() {
    FakeV4l2Ops ops;
    sip::FrameLease lingering_stop;
    sip::FrameLease lingering_destroy;
    {
        sip::BufferManager mgr(&ops);
        REQUIRE(mgr.open("/dev/fake0"));
        REQUIRE(mgr.request_buffers(4));
        REQUIRE(mgr.start_streaming());
        REQUIRE(mgr.dequeue_lease(100, lingering_stop) == sip::LeaseStatus::OK);

        // Stop and restart while old lease is still held!
        REQUIRE(mgr.stop_streaming());
        REQUIRE(mgr.start_streaming());
        int q_after_restart = ops.qbuf_calls;

        // Dropping old-generation lease must NOT QBUF into the new stream.
        lingering_stop.release();
        REQUIRE(ops.qbuf_calls == q_after_restart);
        REQUIRE(mgr.stale_drop_count() == 1);

        // Now keep another lease past ~BufferManager() destruction!
        REQUIRE(mgr.dequeue_lease(100, lingering_destroy) == sip::LeaseStatus::OK);
    }
    assert_clean(ops);
    int q_after_destroy = ops.qbuf_calls;
    lingering_destroy.release(); // must NOT UAF or QBUF into closed fd
    REQUIRE(ops.qbuf_calls == q_after_destroy);
    assert_clean(ops);
    std::cout << "[PASS] test_lingering_lease_after_stop_and_destroy\n";
}

void test_in_flight_limit_and_overflow_and_move() {
    FakeV4l2Ops ops;
    sip::BufferManager mgr1(&ops);
    REQUIRE(mgr1.open("/dev/fake0"));
    REQUIRE(mgr1.request_buffers(4, 2)); // max_in_flight = 2
    REQUIRE(mgr1.start_streaming());

    sip::BufferManager mgr2(std::move(mgr1)); // move-construct
    sip::FrameLease l1, l2, l3;
    REQUIRE(mgr2.dequeue_lease(100, l1) == sip::LeaseStatus::OK);
    REQUIRE(mgr2.dequeue_lease(100, l2) == sip::LeaseStatus::OK);
    REQUIRE(mgr2.dequeue_lease(100, l3) == sip::LeaseStatus::IN_FLIGHT_LIMIT);
    l1.release();
    REQUIRE(mgr2.dequeue_lease(100, l3) == sip::LeaseStatus::OK);
    l2.release();
    l3.release();

    // bytesused > mmap length must be rejected and safely requeued once
    int q_before = ops.qbuf_calls;
    ops.inject_overflow = true;
    sip::FrameLease bad;
    REQUIRE(mgr2.dequeue_lease(100, bad) == sip::LeaseStatus::BYTES_OVERFLOW);
    REQUIRE(!bad.valid());
    REQUIRE(ops.qbuf_calls == q_before + 1);
    REQUIRE(mgr2.in_flight() == 0);
    ops.inject_overflow = false;

    mgr2.close();
    assert_clean(ops);
    std::cout << "[PASS] test_in_flight_limit_and_overflow_and_move\n";
}

} // namespace

int main() {
    test_normal_and_restart();
    test_multi_consumer_refcount();
    test_timeout_and_exception_restart();
    test_lingering_lease_after_stop_and_destroy();
    test_in_flight_limit_and_overflow_and_move();
    std::cout << "ALL W02 BUFFER MANAGER TESTS PASSED.\n";
    return 0;
}
