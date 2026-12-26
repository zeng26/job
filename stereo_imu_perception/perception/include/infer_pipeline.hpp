#ifndef STEREO_IMU_PERCEPTION_INFER_PIPELINE_HPP
#define STEREO_IMU_PERCEPTION_INFER_PIPELINE_HPP

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace sip {

enum class InferQueuePolicy : uint8_t {
    DROP_OLDEST = 0,
    DROP_NEWEST = 1
};

inline const char* infer_queue_policy_str(InferQueuePolicy p) {
    switch (p) {
        case InferQueuePolicy::DROP_OLDEST: return "drop_oldest";
        case InferQueuePolicy::DROP_NEWEST: return "drop_newest";
    }
    return "unknown";
}

enum class InferOutcome : uint8_t {
    PUBLISHED_FRESH = 0,
    EXPIRED_STALE_OUTPUT = 1,
    DROPPED_QUEUE_OLDEST = 2,
    DROPPED_QUEUE_NEWEST = 3,
    DROPPED_INVALID_FRAME = 4,
    DROPPED_INFER_ERROR = 5,
    SHUTDOWN_UNCONSUMED = 6
};

inline const char* infer_outcome_str(InferOutcome o) {
    switch (o) {
        case InferOutcome::PUBLISHED_FRESH: return "published_fresh";
        case InferOutcome::EXPIRED_STALE_OUTPUT: return "expired_stale_output";
        case InferOutcome::DROPPED_QUEUE_OLDEST: return "dropped_queue_oldest";
        case InferOutcome::DROPPED_QUEUE_NEWEST: return "dropped_queue_newest";
        case InferOutcome::DROPPED_INVALID_FRAME: return "dropped_invalid_frame";
        case InferOutcome::DROPPED_INFER_ERROR: return "dropped_infer_error";
        case InferOutcome::SHUTDOWN_UNCONSUMED: return "shutdown_unconsumed";
    }
    return "unknown";
}

// Original capture identity preserved end-to-end (never renumbered across queues/inference).
struct FrameIdMeta {
    std::string source = "cam0";
    uint32_t generation = 1;
    uint32_t sequence = 0;
    uint64_t capture_ns = 0;
    uint64_t decode_start_ns = 0;
    uint64_t decode_end_ns = 0;
    bool valid = true;
};

struct StageTimestamps {
    uint64_t capture_ns = 0;
    uint64_t decode_start_ns = 0;
    uint64_t decode_end_ns = 0;
    uint64_t enqueue_ns = 0;
    uint64_t dequeue_ns = 0;
    uint64_t preprocess_end_ns = 0;
    uint64_t infer_end_ns = 0;
    uint64_t postprocess_end_ns = 0;
    uint64_t publish_ns = 0;

    static double diff_ms(uint64_t end_ns, uint64_t start_ns) {
        return (end_ns >= start_ns) ? (static_cast<double>(end_ns - start_ns) / 1.0e6) : 0.0;
    }

    double decode_ms() const { return diff_ms(decode_end_ns, decode_start_ns); }
    double queue_wait_ms() const { return diff_ms(dequeue_ns, enqueue_ns); }
    double preprocess_ms() const { return diff_ms(preprocess_end_ns, dequeue_ns); }
    double infer_ms() const { return diff_ms(infer_end_ns, preprocess_end_ns); }
    double postprocess_ms() const { return diff_ms(postprocess_end_ns, infer_end_ns); }
    double e2e_age_ms() const { return diff_ms(publish_ns, capture_ns); }
};

template <typename Payload>
struct InferJob {
    FrameIdMeta meta;
    StageTimestamps ts;
    Payload payload;
};

struct InferResultRecord {
    FrameIdMeta meta;
    StageTimestamps ts;
    InferOutcome outcome = InferOutcome::PUBLISHED_FRESH;
    uint32_t num_detections = 0;
};

struct LatencySummary {
    size_t count = 0;
    double mean_ms = 0.0;
    double p50_ms = 0.0;
    double p95_ms = 0.0;
    double p99_ms = 0.0;
    double max_ms = 0.0;
};

// Exact nearest-rank percentile summary: sorted[ceil(p * N) - 1] with N.
inline LatencySummary summarize_latency_ms(const std::vector<double>& samples) {
    LatencySummary out;
    out.count = samples.size();
    if (samples.empty()) return out;

    std::vector<double> sorted = samples;
    std::sort(sorted.begin(), sorted.end());
    long double sum = 0.0L;
    for (size_t i = 0; i < sorted.size(); ++i) {
        sum += static_cast<long double>(sorted[i]);
    }
    double n_d = static_cast<double>(sorted.size());
    out.mean_ms = static_cast<double>(sum / static_cast<long double>(sorted.size()));
    out.max_ms = sorted.back();

    auto rank_val = [&](double q) -> double {
        size_t idx = static_cast<size_t>(std::ceil(q * n_d));
        if (idx == 0U) idx = 1U;
        if (idx > sorted.size()) idx = sorted.size();
        return sorted[idx - 1U];
    };
    out.p50_ms = rank_val(0.50);
    out.p95_ms = rank_val(0.95);
    out.p99_ms = rank_val(0.99);
    return out;
}

template <typename T>
struct PushResult {
    bool enqueued = false;
    bool evicted = false;
    InferOutcome drop_outcome = InferOutcome::DROPPED_QUEUE_OLDEST;
    T dropped_item;
};

// Thread-safe bounded queue with explicit DROP_OLDEST / DROP_NEWEST policy.
template <typename T>
class BoundedInferQueue {
public:
    BoundedInferQueue(size_t capacity, InferQueuePolicy policy)
        : capacity_(std::max<size_t>(1U, capacity)),
          policy_(policy),
          closed_(false),
          max_depth_(0U) {}

    PushResult<T> push(T item) {
        PushResult<T> res;
        std::lock_guard<std::mutex> lk(mu_);
        if (closed_) {
            res.enqueued = false;
            res.evicted = true;
            res.drop_outcome = InferOutcome::SHUTDOWN_UNCONSUMED;
            res.dropped_item = std::move(item);
            return res;
        }
        if (q_.size() >= capacity_) {
            if (policy_ == InferQueuePolicy::DROP_NEWEST) {
                res.enqueued = false;
                res.evicted = true;
                res.drop_outcome = InferOutcome::DROPPED_QUEUE_NEWEST;
                res.dropped_item = std::move(item);
                return res;
            }
            res.evicted = true;
            res.drop_outcome = InferOutcome::DROPPED_QUEUE_OLDEST;
            res.dropped_item = std::move(q_.front());
            q_.pop_front();
        }
        q_.push_back(std::move(item));
        if (q_.size() > max_depth_) max_depth_ = q_.size();
        res.enqueued = true;
        cv_.notify_one();
        return res;
    }

    // Blocks until an item is available or queue is closed and drained.
    bool pop_wait(T& out) {
        std::unique_lock<std::mutex> lk(mu_);
        cv_.wait(lk, [&]() { return !q_.empty() || closed_; });
        if (q_.empty()) return false;
        out = std::move(q_.front());
        q_.pop_front();
        return true;
    }

    // Closes queue; remaining queued items are moved to out_remaining for exact accounting.
    void close_and_drain(std::vector<T>& out_remaining) {
        std::lock_guard<std::mutex> lk(mu_);
        closed_ = true;
        while (!q_.empty()) {
            out_remaining.push_back(std::move(q_.front()));
            q_.pop_front();
        }
        cv_.notify_all();
    }

    void close() {
        std::lock_guard<std::mutex> lk(mu_);
        closed_ = true;
        cv_.notify_all();
    }

    size_t capacity() const { return capacity_; }
    InferQueuePolicy policy() const { return policy_; }
    size_t max_depth() const {
        std::lock_guard<std::mutex> lk(mu_);
        return max_depth_;
    }

private:
    size_t capacity_;
    InferQueuePolicy policy_;
    mutable std::mutex mu_;
    std::condition_variable cv_;
    std::deque<T> q_;
    bool closed_;
    size_t max_depth_;
};

struct PipelineStats {
    uint64_t submitted = 0;
    uint64_t published_fresh = 0;
    uint64_t expired_stale = 0;
    uint64_t dropped_queue_oldest = 0;
    uint64_t dropped_queue_newest = 0;
    uint64_t dropped_invalid = 0;
    uint64_t dropped_infer_error = 0;
    uint64_t shutdown_unconsumed = 0;

    uint64_t total_accounted() const {
        return published_fresh + expired_stale + dropped_queue_oldest +
               dropped_queue_newest + dropped_invalid + dropped_infer_error +
               shutdown_unconsumed;
    }

    bool conserved() const {
        return total_accounted() == submitted;
    }
};

// Enforces frame freshness limit and records exact per-stage latency accounting.
class FreshnessLedger {
public:
    explicit FreshnessLedger(uint64_t max_age_ns = 150000000ULL)
        : max_age_ns_(max_age_ns) {}

    void record_submitted() { ++stats_.submitted; }

    void record_drop(InferOutcome reason) {
        switch (reason) {
            case InferOutcome::DROPPED_QUEUE_OLDEST: ++stats_.dropped_queue_oldest; break;
            case InferOutcome::DROPPED_QUEUE_NEWEST: ++stats_.dropped_queue_newest; break;
            case InferOutcome::DROPPED_INVALID_FRAME: ++stats_.dropped_invalid; break;
            case InferOutcome::DROPPED_INFER_ERROR: ++stats_.dropped_infer_error; break;
            case InferOutcome::SHUTDOWN_UNCONSUMED: ++stats_.shutdown_unconsumed; break;
            default: break;
        }
    }

    InferOutcome record_completion(const StageTimestamps& ts) {
        decode_ms_.push_back(ts.decode_ms());
        queue_wait_ms_.push_back(ts.queue_wait_ms());
        preprocess_ms_.push_back(ts.preprocess_ms());
        infer_ms_.push_back(ts.infer_ms());
        postprocess_ms_.push_back(ts.postprocess_ms());

        uint64_t age_ns = (ts.publish_ns >= ts.capture_ns) ? (ts.publish_ns - ts.capture_ns) : 0ULL;
        e2e_age_ms_.push_back(static_cast<double>(age_ns) / 1.0e6);

        if (max_age_ns_ > 0ULL && age_ns > max_age_ns_) {
            ++stats_.expired_stale;
            return InferOutcome::EXPIRED_STALE_OUTPUT;
        }
        ++stats_.published_fresh;
        return InferOutcome::PUBLISHED_FRESH;
    }

    const PipelineStats& stats() const { return stats_; }
    uint64_t max_age_ns() const { return max_age_ns_; }

    LatencySummary decode_summary() const { return summarize_latency_ms(decode_ms_); }
    LatencySummary queue_wait_summary() const { return summarize_latency_ms(queue_wait_ms_); }
    LatencySummary preprocess_summary() const { return summarize_latency_ms(preprocess_ms_); }
    LatencySummary infer_summary() const { return summarize_latency_ms(infer_ms_); }
    LatencySummary postprocess_summary() const { return summarize_latency_ms(postprocess_ms_); }
    LatencySummary e2e_age_summary() const { return summarize_latency_ms(e2e_age_ms_); }

private:
    uint64_t max_age_ns_;
    PipelineStats stats_;
    std::vector<double> decode_ms_;
    std::vector<double> queue_wait_ms_;
    std::vector<double> preprocess_ms_;
    std::vector<double> infer_ms_;
    std::vector<double> postprocess_ms_;
    std::vector<double> e2e_age_ms_;
};

} // namespace sip

#endif // STEREO_IMU_PERCEPTION_INFER_PIPELINE_HPP
