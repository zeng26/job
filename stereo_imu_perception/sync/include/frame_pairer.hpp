#ifndef STEREO_IMU_PERCEPTION_FRAME_PAIRER_HPP
#define STEREO_IMU_PERCEPTION_FRAME_PAIRER_HPP

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <limits>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace sip {

enum class Side : uint8_t {
    LEFT = 0,
    RIGHT = 1
};

enum class SyncDropReason : uint8_t {
    NONE = 0,
    WRONG_CLOCK_DOMAIN = 1,
    DUPLICATE_FRAME = 2,
    WINDOW_EXCEEDED = 3,
    WAIT_TIMEOUT_EXPIRED = 4,
    GENERATION_RESET_FLUSH = 5,
    QUEUE_OVERFLOW_OLDEST = 6
};

inline const char* sync_drop_reason_str(SyncDropReason r) {
    switch (r) {
        case SyncDropReason::NONE: return "";
        case SyncDropReason::WRONG_CLOCK_DOMAIN: return "wrong_clock_domain";
        case SyncDropReason::DUPLICATE_FRAME: return "duplicate_frame";
        case SyncDropReason::WINDOW_EXCEEDED: return "window_exceeded";
        case SyncDropReason::WAIT_TIMEOUT_EXPIRED: return "wait_timeout_expired";
        case SyncDropReason::GENERATION_RESET_FLUSH: return "generation_reset_flush";
        case SyncDropReason::QUEUE_OVERFLOW_OLDEST: return "queue_overflow_oldest";
    }
    return "unknown";
}

struct SyncFrame {
    Side side = Side::LEFT;
    uint32_t generation = 1;
    uint32_t sequence = 0;
    int64_t trigger_id = -1; // >= 0 when backed by validated hardware trigger ID
    uint64_t stamp_ns = 0;
    uint64_t arrive_ns = 0;
    std::string clock_id;
};

struct PairedResult {
    uint64_t pair_id = 0;
    SyncFrame left;
    SyncFrame right;
    int64_t delta_ns = 0; // right.stamp_ns - left.stamp_ns
    bool by_trigger_id = false;
};

struct DroppedSyncEvent {
    SyncFrame frame;
    SyncDropReason reason = SyncDropReason::NONE;
};

struct PairerConfig {
    uint64_t max_window_ns = 5000000ULL;       // 5 ms
    uint64_t max_wait_ns = 60000000ULL;        // 60 ms
    uint64_t reorder_hold_ns = 0ULL;           // hold briefly so out-of-order closer frame wins
    size_t max_pending_per_side = 64;
    size_t max_seen_history = 512;
    std::string required_clock_id = "monotonic";
    bool prefer_trigger_id = true;
};

struct PairerStats {
    uint64_t left_received = 0;
    uint64_t right_received = 0;
    uint64_t valid_pairs = 0;
    uint64_t pairs_by_trigger_id = 0;
    uint64_t pairs_by_nearest = 0;
    uint64_t generation_resets = 0;
    uint64_t dropped_wrong_clock = 0;
    uint64_t dropped_duplicate = 0;
    uint64_t dropped_window_exceeded = 0;
    uint64_t dropped_wait_timeout = 0;
    uint64_t dropped_gen_flush = 0;
    uint64_t dropped_queue_overflow = 0;

    uint64_t total_dropped() const {
        return dropped_wrong_clock + dropped_duplicate + dropped_window_exceeded +
               dropped_wait_timeout + dropped_gen_flush + dropped_queue_overflow;
    }

    double pair_rate() const {
        uint64_t denom = std::max(left_received, right_received);
        return (denom > 0) ? (static_cast<double>(valid_pairs) / static_cast<double>(denom)) : 0.0;
    }
};

// One-to-one nearest-neighbor frame pairer within a unified clock domain.
// - Prefers validated trigger_id matches when available on both sides.
// - Handles out-of-order arrivals via stamp_ns-sorted pending queues and
//   optional reorder_hold_ns before committing timestamp matches.
// - Rejects duplicate (generation, sequence) frames and mismatched clock_id.
// - Immediately flushes stale pending frames on generation increment.
class FramePairer {
public:
    explicit FramePairer(const PairerConfig& cfg)
        : cfg_(cfg),
          has_generation_(false),
          current_gen_(0),
          next_pair_id_(1),
          latest_time_ns_(0) {}

    void push(const SyncFrame& f,
              std::vector<PairedResult>& out_pairs,
              std::vector<DroppedSyncEvent>& out_drops) {
        if (f.side == Side::LEFT) ++stats_.left_received;
        else ++stats_.right_received;

        if (!cfg_.required_clock_id.empty() && f.clock_id != cfg_.required_clock_id) {
            record_drop(f, SyncDropReason::WRONG_CLOCK_DOMAIN, out_drops);
            return;
        }

        if (!has_generation_) {
            has_generation_ = true;
            current_gen_ = f.generation;
        } else if (f.generation > current_gen_) {
            flush_all_with_reason(SyncDropReason::GENERATION_RESET_FLUSH, out_drops);
            seen_[0].clear();
            seen_order_[0].clear();
            seen_[1].clear();
            seen_order_[1].clear();
            current_gen_ = f.generation;
            latest_time_ns_ = 0;
            ++stats_.generation_resets;
        } else if (f.generation < current_gen_) {
            record_drop(f, SyncDropReason::GENERATION_RESET_FLUSH, out_drops);
            return;
        }

        uint8_t sidx = (f.side == Side::LEFT) ? 0 : 1;
        uint64_t key = (static_cast<uint64_t>(f.generation) << 32) | static_cast<uint64_t>(f.sequence);
        if (seen_[sidx].find(key) != seen_[sidx].end()) {
            record_drop(f, SyncDropReason::DUPLICATE_FRAME, out_drops);
            return;
        }
        remember_seen(sidx, key);

        uint64_t ref_now = (f.arrive_ns > 0) ? f.arrive_ns : f.stamp_ns;
        if (ref_now > latest_time_ns_) latest_time_ns_ = ref_now;
        if (f.stamp_ns > latest_time_ns_) latest_time_ns_ = f.stamp_ns;

        std::deque<SyncFrame>& my_q = (f.side == Side::LEFT) ? left_pending_ : right_pending_;
        if (my_q.size() >= cfg_.max_pending_per_side) {
            SyncFrame old = my_q.front();
            my_q.pop_front();
            record_drop(old, SyncDropReason::QUEUE_OVERFLOW_OLDEST, out_drops);
        }
        insert_sorted(my_q, f);

        try_match(false, out_pairs);
        expire_old(out_pairs, out_drops);
    }

    void flush(std::vector<PairedResult>& out_pairs,
               std::vector<DroppedSyncEvent>& out_drops) {
        try_match(true, out_pairs);
        while (!left_pending_.empty() || !right_pending_.empty()) {
            if (!left_pending_.empty() &&
                (right_pending_.empty() || left_pending_.front().stamp_ns <= right_pending_.front().stamp_ns)) {
                SyncFrame f = left_pending_.front();
                left_pending_.pop_front();
                SyncDropReason r = has_nearby_outside_window(f, right_pending_)
                                       ? SyncDropReason::WINDOW_EXCEEDED
                                       : SyncDropReason::WAIT_TIMEOUT_EXPIRED;
                record_drop(f, r, out_drops);
            } else {
                SyncFrame f = right_pending_.front();
                right_pending_.pop_front();
                SyncDropReason r = has_nearby_outside_window(f, left_pending_)
                                       ? SyncDropReason::WINDOW_EXCEEDED
                                       : SyncDropReason::WAIT_TIMEOUT_EXPIRED;
                record_drop(f, r, out_drops);
            }
        }
    }

    const PairerStats& stats() const { return stats_; }
    size_t pending_left() const { return left_pending_.size(); }
    size_t pending_right() const { return right_pending_.size(); }

private:
    static uint64_t abs_diff(uint64_t a, uint64_t b) {
        return (a >= b) ? (a - b) : (b - a);
    }

    static void insert_sorted(std::deque<SyncFrame>& q, const SyncFrame& f) {
        std::deque<SyncFrame>::iterator it = q.end();
        while (it != q.begin()) {
            std::deque<SyncFrame>::iterator prev = it;
            --prev;
            if (prev->stamp_ns <= f.stamp_ns) break;
            it = prev;
        }
        q.insert(it, f);
    }

    void remember_seen(uint8_t sidx, uint64_t key) {
        seen_[sidx].insert(key);
        seen_order_[sidx].push_back(key);
        while (seen_order_[sidx].size() > cfg_.max_seen_history) {
            uint64_t old = seen_order_[sidx].front();
            seen_order_[sidx].pop_front();
            seen_[sidx].erase(old);
        }
    }

    void record_drop(const SyncFrame& f, SyncDropReason r,
                     std::vector<DroppedSyncEvent>& out_drops) {
        switch (r) {
            case SyncDropReason::WRONG_CLOCK_DOMAIN: ++stats_.dropped_wrong_clock; break;
            case SyncDropReason::DUPLICATE_FRAME: ++stats_.dropped_duplicate; break;
            case SyncDropReason::WINDOW_EXCEEDED: ++stats_.dropped_window_exceeded; break;
            case SyncDropReason::WAIT_TIMEOUT_EXPIRED: ++stats_.dropped_wait_timeout; break;
            case SyncDropReason::GENERATION_RESET_FLUSH: ++stats_.dropped_gen_flush; break;
            case SyncDropReason::QUEUE_OVERFLOW_OLDEST: ++stats_.dropped_queue_overflow; break;
            default: break;
        }
        DroppedSyncEvent ev;
        ev.frame = f;
        ev.reason = r;
        out_drops.push_back(ev);
    }

    void flush_all_with_reason(SyncDropReason r,
                               std::vector<DroppedSyncEvent>& out_drops) {
        while (!left_pending_.empty()) {
            record_drop(left_pending_.front(), r, out_drops);
            left_pending_.pop_front();
        }
        while (!right_pending_.empty()) {
            record_drop(right_pending_.front(), r, out_drops);
            right_pending_.pop_front();
        }
    }

    void emit_pair(const SyncFrame& l, const SyncFrame& r, bool by_trig,
                   std::vector<PairedResult>& out_pairs) {
        PairedResult pr;
        pr.pair_id = next_pair_id_++;
        pr.left = l;
        pr.right = r;
        pr.delta_ns = static_cast<int64_t>(r.stamp_ns) - static_cast<int64_t>(l.stamp_ns);
        pr.by_trigger_id = by_trig;
        out_pairs.push_back(pr);
        ++stats_.valid_pairs;
        if (by_trig) ++stats_.pairs_by_trigger_id;
        else ++stats_.pairs_by_nearest;
    }

    bool has_nearby_outside_window(const SyncFrame& f,
                                   const std::deque<SyncFrame>& other) const {
        for (size_t i = 0; i < other.size(); ++i) {
            if (abs_diff(f.stamp_ns, other[i].stamp_ns) <= cfg_.max_wait_ns) {
                return true;
            }
        }
        return false;
    }

    void match_trigger_ids(std::vector<PairedResult>& out_pairs) {
        if (!cfg_.prefer_trigger_id) return;
        size_t li = 0;
        while (li < left_pending_.size()) {
            if (left_pending_[li].trigger_id < 0) {
                ++li;
                continue;
            }
            bool matched = false;
            for (size_t ri = 0; ri < right_pending_.size(); ++ri) {
                if (right_pending_[ri].trigger_id == left_pending_[li].trigger_id &&
                    right_pending_[ri].generation == left_pending_[li].generation) {
                    SyncFrame l = left_pending_[li];
                    SyncFrame r = right_pending_[ri];
                    left_pending_.erase(left_pending_.begin() + static_cast<long>(li));
                    right_pending_.erase(right_pending_.begin() + static_cast<long>(ri));
                    emit_pair(l, r, true, out_pairs);
                    matched = true;
                    break;
                }
            }
            if (!matched) ++li;
        }
    }

    void try_match(bool force_ready, std::vector<PairedResult>& out_pairs) {
        match_trigger_ids(out_pairs);

        for (;;) {
            if (left_pending_.empty() || right_pending_.empty()) break;

            // Find globally closest pair inside max_window_ns among ready candidates.
            bool found = false;
            size_t best_l = 0, best_r = 0;
            uint64_t best_diff = std::numeric_limits<uint64_t>::max();

            for (size_t li = 0; li < left_pending_.size(); ++li) {
                const SyncFrame& lf = left_pending_[li];
                // Skip frames that still have a valid trigger_id waiting for exact ID match
                // unless force_ready is false and we only fall back when trigger_id < 0.
                if (cfg_.prefer_trigger_id && lf.trigger_id >= 0) continue;
                bool l_ready = force_ready ||
                               (cfg_.reorder_hold_ns == 0) ||
                               (latest_time_ns_ >= lf.stamp_ns + cfg_.reorder_hold_ns);
                if (!l_ready) continue;

                for (size_t ri = 0; ri < right_pending_.size(); ++ri) {
                    const SyncFrame& rf = right_pending_[ri];
                    if (cfg_.prefer_trigger_id && rf.trigger_id >= 0) continue;
                    bool r_ready = force_ready ||
                                   (cfg_.reorder_hold_ns == 0) ||
                                   (latest_time_ns_ >= rf.stamp_ns + cfg_.reorder_hold_ns);
                    if (!r_ready) continue;

                    uint64_t d = abs_diff(lf.stamp_ns, rf.stamp_ns);
                    if (d <= cfg_.max_window_ns && d < best_diff) {
                        found = true;
                        best_diff = d;
                        best_l = li;
                        best_r = ri;
                    }
                }
            }

            if (!found) break;
            SyncFrame l = left_pending_[best_l];
            SyncFrame r = right_pending_[best_r];
            left_pending_.erase(left_pending_.begin() + static_cast<long>(best_l));
            right_pending_.erase(right_pending_.begin() + static_cast<long>(best_r));
            emit_pair(l, r, false, out_pairs);
        }
    }

    void expire_old(std::vector<PairedResult>& out_pairs,
                    std::vector<DroppedSyncEvent>& out_drops) {
        bool progressed = true;
        while (progressed) {
            progressed = false;
            bool l_exp = !left_pending_.empty() &&
                         latest_time_ns_ > left_pending_.front().stamp_ns + cfg_.max_wait_ns;
            bool r_exp = !right_pending_.empty() &&
                         latest_time_ns_ > right_pending_.front().stamp_ns + cfg_.max_wait_ns;
            if (!l_exp && !r_exp) break;

            // Last-chance match before dropping any expired frame.
            try_match(true, out_pairs);

            l_exp = !left_pending_.empty() &&
                    latest_time_ns_ > left_pending_.front().stamp_ns + cfg_.max_wait_ns;
            r_exp = !right_pending_.empty() &&
                    latest_time_ns_ > right_pending_.front().stamp_ns + cfg_.max_wait_ns;
            if (l_exp && (!r_exp || left_pending_.front().stamp_ns <= right_pending_.front().stamp_ns)) {
                SyncFrame f = left_pending_.front();
                left_pending_.pop_front();
                SyncDropReason r = has_nearby_outside_window(f, right_pending_)
                                       ? SyncDropReason::WINDOW_EXCEEDED
                                       : SyncDropReason::WAIT_TIMEOUT_EXPIRED;
                record_drop(f, r, out_drops);
                progressed = true;
            } else if (r_exp) {
                SyncFrame f = right_pending_.front();
                right_pending_.pop_front();
                SyncDropReason r = has_nearby_outside_window(f, left_pending_)
                                       ? SyncDropReason::WINDOW_EXCEEDED
                                       : SyncDropReason::WAIT_TIMEOUT_EXPIRED;
                record_drop(f, r, out_drops);
                progressed = true;
            }
        }
    }

    PairerConfig cfg_;
    bool has_generation_;
    uint32_t current_gen_;
    uint64_t next_pair_id_;
    uint64_t latest_time_ns_;
    std::deque<SyncFrame> left_pending_;
    std::deque<SyncFrame> right_pending_;
    std::set<uint64_t> seen_[2];
    std::deque<uint64_t> seen_order_[2];
    PairerStats stats_;
};

} // namespace sip

#endif // STEREO_IMU_PERCEPTION_FRAME_PAIRER_HPP
