#ifndef STEREO_IMU_PERCEPTION_CLOCK_MAPPER_HPP
#define STEREO_IMU_PERCEPTION_CLOCK_MAPPER_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <vector>

namespace sip {

enum class ClockSampleStatus : uint8_t {
    ACCEPTED = 0,
    INVALID_ORDER = 1,
    RTT_EXCEEDS_MAX = 2,
    RTT_OUTLIER_SPIKE = 3,
    RESIDUAL_OUTLIER = 4,
    STALE_GENERATION = 5
};

inline const char* clock_sample_status_str(ClockSampleStatus s) {
    switch (s) {
        case ClockSampleStatus::ACCEPTED: return "accepted";
        case ClockSampleStatus::INVALID_ORDER: return "invalid_order";
        case ClockSampleStatus::RTT_EXCEEDS_MAX: return "rtt_exceeds_max";
        case ClockSampleStatus::RTT_OUTLIER_SPIKE: return "rtt_outlier_spike";
        case ClockSampleStatus::RESIDUAL_OUTLIER: return "residual_outlier";
        case ClockSampleStatus::STALE_GENERATION: return "stale_generation";
    }
    return "unknown";
}

struct ClockSample {
    uint32_t generation = 1;
    uint64_t seq = 0;
    uint64_t host_tx_ns = 0;
    uint64_t mcu_ts_ns = 0;
    uint64_t host_rx_ns = 0;

    bool valid_order() const { return host_rx_ns >= host_tx_ns; }

    uint64_t rtt_ns() const {
        return valid_order() ? (host_rx_ns - host_tx_ns) : 0ULL;
    }

    uint64_t host_mid_ns() const {
        return valid_order() ? (host_tx_ns + (host_rx_ns - host_tx_ns) / 2ULL) : host_tx_ns;
    }
};

struct ClockMapperConfig {
    uint64_t max_rtt_ns = 5000000ULL;            // hard RTT cap: 5 ms
    bool use_mad_rtt_filter = true;              // reject RTT spikes above median + k * 1.4826 * MAD
    double rtt_mad_multiplier = 4.0;
    uint64_t min_rtt_slack_ns = 200000ULL;       // 0.2 ms floor above median RTT
    bool enable_residual_reject = true;          // 2-pass robust OLS rejecting asymmetric spikes
    double residual_mad_multiplier = 4.5;
    uint64_t min_residual_slack_ns = 150000ULL;  // 0.15 ms floor around median residual
    size_t window_size = 256;                    // rolling max RTT-passing samples kept for fit
    size_t min_samples = 4;
    uint64_t min_span_ns = 100000000ULL;         // 100 ms min MCU span for well-conditioned slope
    bool detect_backward_mcu_reset = true;       // auto-reset even if generation was not bumped
    uint64_t max_backward_glitch_ns = 0ULL;
};

struct ClockFitModel {
    bool valid = false;
    uint32_t generation = 0;
    uint32_t fit_epoch = 0;
    uint64_t mcu_anchor_ns = 0;
    uint64_t host_anchor_ns = 0;
    // host_ns ~= host_anchor_ns + intercept_ns + slope * (mcu_ns - mcu_anchor_ns)
    double slope = 1.0;
    double intercept_ns = 0.0;
    // Fixed-offset baselines computed on the exact same inlier set: host_ns ~= mcu_ns + offset
    int64_t fixed_offset_mean_ns = 0;
    int64_t fixed_offset_median_ns = 0;
    double rtt_median_ns = 0.0;
    double rtt_threshold_ns = 0.0;
    double train_rms_linear_ns = 0.0;
    double train_rms_fixed_ns = 0.0;
    size_t samples_in_window = 0;
    size_t inlier_count = 0;

    double drift_ppm() const {
        return (slope - 1.0) * 1.0e6;
    }

    uint64_t map_linear_ns(uint64_t mcu_ts_ns) const {
        long double dx = static_cast<long double>(mcu_ts_ns) -
                         static_cast<long double>(mcu_anchor_ns);
        long double est = static_cast<long double>(host_anchor_ns) +
                          static_cast<long double>(intercept_ns) +
                          static_cast<long double>(slope) * dx;
        if (est <= 0.0L) return 0ULL;
        return static_cast<uint64_t>(std::llround(est));
    }

    uint64_t map_fixed_ns(uint64_t mcu_ts_ns, bool use_median = true) const {
        int64_t off = use_median ? fixed_offset_median_ns : fixed_offset_mean_ns;
        long double est = static_cast<long double>(mcu_ts_ns) + static_cast<long double>(off);
        if (est <= 0.0L) return 0ULL;
        return static_cast<uint64_t>(std::llround(est));
    }
};

struct ClockUpdateResult {
    ClockSampleStatus status = ClockSampleStatus::ACCEPTED;
    bool triggered_reset = false;
    bool refitted = false;
    uint64_t rtt_ns = 0;
};

struct ClockMapperStats {
    uint64_t total_observed = 0;
    uint64_t accepted_in_window = 0;
    uint64_t rejected_invalid_order = 0;
    uint64_t rejected_rtt_max = 0;
    uint64_t rejected_rtt_outlier = 0;
    uint64_t rejected_residual_outlier = 0;
    uint64_t rejected_stale_gen = 0;
    uint64_t generation_resets = 0;
    uint64_t backward_mcu_resets = 0;
    uint64_t refit_count = 0;
};

struct ErrorSummaryStats {
    size_t count = 0;
    double mean = 0.0;
    double rmse = 0.0;
    double p50 = 0.0;
    double p95 = 0.0;
    double p99 = 0.0;
    double max_val = 0.0;
};

inline double compute_median(std::vector<double> values) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    size_t n = values.size();
    if ((n % 2U) == 1U) return values[n / 2U];
    return 0.5 * (values[n / 2U - 1U] + values[n / 2U]);
}

inline double compute_mad(const std::vector<double>& values, double med) {
    if (values.empty()) return 0.0;
    std::vector<double> devs;
    devs.reserve(values.size());
    for (size_t i = 0; i < values.size(); ++i) {
        devs.push_back(std::fabs(values[i] - med));
    }
    return compute_median(devs);
}

// P99 uses exact nearest-rank definition: sorted[ceil(p * N) - 1] with reported N.
inline ErrorSummaryStats summarize_abs_errors(const std::vector<double>& abs_errors) {
    ErrorSummaryStats out;
    out.count = abs_errors.size();
    if (abs_errors.empty()) return out;

    std::vector<double> sorted = abs_errors;
    std::sort(sorted.begin(), sorted.end());

    long double sum = 0.0L;
    long double sq_sum = 0.0L;
    for (size_t i = 0; i < sorted.size(); ++i) {
        sum += static_cast<long double>(sorted[i]);
        sq_sum += static_cast<long double>(sorted[i]) * static_cast<long double>(sorted[i]);
    }
    double n_d = static_cast<double>(sorted.size());
    out.mean = static_cast<double>(sum / static_cast<long double>(sorted.size()));
    out.rmse = std::sqrt(static_cast<double>(sq_sum / static_cast<long double>(sorted.size())));
    out.max_val = sorted.back();

    auto rank_val = [&](double q) -> double {
        size_t idx = static_cast<size_t>(std::ceil(q * n_d));
        if (idx == 0U) idx = 1U;
        if (idx > sorted.size()) idx = sorted.size();
        return sorted[idx - 1U];
    };
    out.p50 = rank_val(0.50);
    out.p95 = rank_val(0.95);
    out.p99 = rank_val(0.99);
    return out;
}

// Robust cross-clock linear estimator: host_ns ~= a * mcu_ns + b.
// - Centers coordinates in long double to eliminate catastrophic cancellation at large uptimes.
// - Rejects hard RTT violations, adaptive median/MAD RTT spikes, and asymmetric residual outliers.
// - Flushes state immediately on generation increment or backward MCU timestamp jump.
class ClockMapper {
public:
    explicit ClockMapper(const ClockMapperConfig& cfg = ClockMapperConfig())
        : cfg_(cfg),
          has_generation_(false),
          current_gen_(0),
          fit_epoch_(0),
          has_last_mcu_(false),
          last_mcu_ns_(0) {}

    ClockUpdateResult observe(const ClockSample& s) {
        ClockUpdateResult res;
        ++stats_.total_observed;

        if (!s.valid_order()) {
            ++stats_.rejected_invalid_order;
            res.status = ClockSampleStatus::INVALID_ORDER;
            return res;
        }
        res.rtt_ns = s.rtt_ns();

        if (!has_generation_) {
            has_generation_ = true;
            current_gen_ = s.generation;
            fit_epoch_ = 1;
        } else if (s.generation > current_gen_) {
            reset_state(s.generation, false);
            res.triggered_reset = true;
        } else if (s.generation < current_gen_) {
            ++stats_.rejected_stale_gen;
            res.status = ClockSampleStatus::STALE_GENERATION;
            return res;
        } else if (cfg_.detect_backward_mcu_reset && has_last_mcu_ &&
                   s.mcu_ts_ns + cfg_.max_backward_glitch_ns < last_mcu_ns_) {
            reset_state(s.generation, true);
            res.triggered_reset = true;
        }

        if (res.rtt_ns > cfg_.max_rtt_ns) {
            ++stats_.rejected_rtt_max;
            res.status = ClockSampleStatus::RTT_EXCEEDS_MAX;
            return res;
        }

        // Only advance backward-jump tracker for RTT-valid samples within the active generation.
        if (!has_last_mcu_ || s.mcu_ts_ns >= last_mcu_ns_) {
            has_last_mcu_ = true;
            last_mcu_ns_ = s.mcu_ts_ns;
        }

        // Keep window bounded before fitting.
        if (cfg_.window_size > 0 && window_.size() >= cfg_.window_size) {
            window_.pop_front();
        }
        Entry e;
        e.sample = s;
        e.rtt_ns = res.rtt_ns;
        e.host_mid_ns = s.host_mid_ns();
        window_.push_back(e);

        ClockSampleStatus last_status = ClockSampleStatus::ACCEPTED;
        bool did_fit = refit_internal(last_status);
        res.refitted = did_fit;
        res.status = last_status;
        if (last_status == ClockSampleStatus::RTT_OUTLIER_SPIKE) {
            ++stats_.rejected_rtt_outlier;
        } else if (last_status == ClockSampleStatus::RESIDUAL_OUTLIER) {
            ++stats_.rejected_residual_outlier;
        } else {
            ++stats_.accepted_in_window;
        }
        return res;
    }

    // Read-only classification for an independent test sample against the frozen model.
    ClockSampleStatus classify_sample(const ClockSample& s) const {
        if (!s.valid_order()) return ClockSampleStatus::INVALID_ORDER;
        if (!has_generation_ || s.generation < current_gen_) {
            return ClockSampleStatus::STALE_GENERATION;
        }
        uint64_t rtt = s.rtt_ns();
        if (rtt > cfg_.max_rtt_ns) return ClockSampleStatus::RTT_EXCEEDS_MAX;
        if (model_.valid && cfg_.use_mad_rtt_filter && model_.rtt_threshold_ns > 0.0 &&
            static_cast<double>(rtt) > model_.rtt_threshold_ns) {
            return ClockSampleStatus::RTT_OUTLIER_SPIKE;
        }
        return ClockSampleStatus::ACCEPTED;
    }

    bool is_fitted() const { return model_.valid; }
    uint32_t current_generation() const { return current_gen_; }
    uint32_t fit_epoch() const { return fit_epoch_; }
    const ClockFitModel& model() const { return model_; }
    const ClockMapperStats& stats() const { return stats_; }
    size_t window_count() const { return window_.size(); }

    bool map_mcu_to_host(uint32_t generation, uint64_t mcu_ts_ns, uint64_t& out_host_ns) const {
        if (!model_.valid || generation != current_gen_) return false;
        out_host_ns = model_.map_linear_ns(mcu_ts_ns);
        return true;
    }

    bool map_mcu_to_host_fixed(uint32_t generation, uint64_t mcu_ts_ns,
                               uint64_t& out_host_ns, bool use_median = true) const {
        if (!model_.valid || generation != current_gen_) return false;
        out_host_ns = model_.map_fixed_ns(mcu_ts_ns, use_median);
        return true;
    }

    // Signed residual: observed host midpoint minus model prediction (ns).
    bool residual_linear_ns(const ClockSample& s, double& out_ns) const {
        if (!model_.valid || !s.valid_order() || s.generation != current_gen_) return false;
        long double pred = static_cast<long double>(model_.host_anchor_ns) +
                           static_cast<long double>(model_.intercept_ns) +
                           static_cast<long double>(model_.slope) *
                               (static_cast<long double>(s.mcu_ts_ns) -
                                static_cast<long double>(model_.mcu_anchor_ns));
        out_ns = static_cast<double>(static_cast<long double>(s.host_mid_ns()) - pred);
        return true;
    }

    bool residual_fixed_ns(const ClockSample& s, double& out_ns, bool use_median = true) const {
        if (!model_.valid || !s.valid_order() || s.generation != current_gen_) return false;
        int64_t off = use_median ? model_.fixed_offset_median_ns : model_.fixed_offset_mean_ns;
        long double pred = static_cast<long double>(s.mcu_ts_ns) + static_cast<long double>(off);
        out_ns = static_cast<double>(static_cast<long double>(s.host_mid_ns()) - pred);
        return true;
    }

private:
    struct Entry {
        ClockSample sample;
        uint64_t rtt_ns = 0;
        uint64_t host_mid_ns = 0;
    };

    void reset_state(uint32_t new_gen, bool backward_auto) {
        window_.clear();
        model_ = ClockFitModel();
        current_gen_ = new_gen;
        ++fit_epoch_;
        has_last_mcu_ = false;
        last_mcu_ns_ = 0;
        ++stats_.generation_resets;
        if (backward_auto) ++stats_.backward_mcu_resets;
    }

    static bool fit_ols_centered(const std::vector<Entry>& pts,
                                 const std::vector<size_t>& idx,
                                 uint64_t& out_x0,
                                 uint64_t& out_y0,
                                 double& out_slope,
                                 double& out_intercept) {
        if (idx.size() < 2U) return false;
        out_x0 = pts[idx[0]].sample.mcu_ts_ns;
        out_y0 = pts[idx[0]].host_mid_ns;

        long double mean_x = 0.0L;
        long double mean_y = 0.0L;
        for (size_t k = 0; k < idx.size(); ++k) {
            const Entry& e = pts[idx[k]];
            mean_x += static_cast<long double>(e.sample.mcu_ts_ns) - static_cast<long double>(out_x0);
            mean_y += static_cast<long double>(e.host_mid_ns) - static_cast<long double>(out_y0);
        }
        long double n_ld = static_cast<long double>(idx.size());
        mean_x /= n_ld;
        mean_y /= n_ld;

        long double sxx = 0.0L;
        long double sxy = 0.0L;
        for (size_t k = 0; k < idx.size(); ++k) {
            const Entry& e = pts[idx[k]];
            long double dx = (static_cast<long double>(e.sample.mcu_ts_ns) - static_cast<long double>(out_x0)) - mean_x;
            long double dy = (static_cast<long double>(e.host_mid_ns) - static_cast<long double>(out_y0)) - mean_y;
            sxx += dx * dx;
            sxy += dx * dy;
        }
        if (sxx <= 0.0L) return false;

        long double slope_ld = sxy / sxx;
        long double intercept_ld = mean_y - slope_ld * mean_x;
        if (!std::isfinite(static_cast<double>(slope_ld)) ||
            !std::isfinite(static_cast<double>(intercept_ld))) {
            return false;
        }
        out_slope = static_cast<double>(slope_ld);
        out_intercept = static_cast<double>(intercept_ld);
        return true;
    }

    static bool has_sufficient_span(const std::vector<Entry>& pts,
                                    const std::vector<size_t>& idx,
                                    uint64_t min_span_ns) {
        if (idx.size() < 2U) return false;
        uint64_t lo = pts[idx[0]].sample.mcu_ts_ns;
        uint64_t hi = lo;
        for (size_t k = 1; k < idx.size(); ++k) {
            uint64_t t = pts[idx[k]].sample.mcu_ts_ns;
            if (t < lo) lo = t;
            if (t > hi) hi = t;
        }
        return (hi - lo) >= min_span_ns;
    }

    bool refit_internal(ClockSampleStatus& last_sample_status) {
        last_sample_status = ClockSampleStatus::ACCEPTED;
        if (window_.empty()) return false;

        std::vector<Entry> all_pts(window_.begin(), window_.end());
        std::vector<double> rtts;
        rtts.reserve(all_pts.size());
        for (size_t i = 0; i < all_pts.size(); ++i) {
            rtts.push_back(static_cast<double>(all_pts[i].rtt_ns));
        }

        double rtt_med = compute_median(rtts);
        double rtt_mad = compute_mad(rtts, rtt_med);
        double rtt_thr = static_cast<double>(cfg_.max_rtt_ns);
        if (cfg_.use_mad_rtt_filter && all_pts.size() >= cfg_.min_samples) {
            double sigma = 1.4826 * rtt_mad;
            double slack = std::max(static_cast<double>(cfg_.min_rtt_slack_ns),
                                    cfg_.rtt_mad_multiplier * sigma);
            rtt_thr = std::min(rtt_thr, rtt_med + slack);
        }

        std::vector<size_t> rtt_inliers;
        rtt_inliers.reserve(all_pts.size());
        for (size_t i = 0; i < all_pts.size(); ++i) {
            if (!cfg_.use_mad_rtt_filter || all_pts.size() < cfg_.min_samples ||
                static_cast<double>(all_pts[i].rtt_ns) <= rtt_thr) {
                rtt_inliers.push_back(i);
            }
        }
        if (cfg_.use_mad_rtt_filter && all_pts.size() >= cfg_.min_samples &&
            static_cast<double>(all_pts.back().rtt_ns) > rtt_thr) {
            last_sample_status = ClockSampleStatus::RTT_OUTLIER_SPIKE;
            // Do not disturb existing fit when latest sample is purely an RTT outlier.
            if (model_.valid) return false;
        }

        if (rtt_inliers.size() < cfg_.min_samples ||
            !has_sufficient_span(all_pts, rtt_inliers, cfg_.min_span_ns)) {
            return false;
        }

        uint64_t x0 = 0, y0 = 0;
        double slope = 1.0, intercept = 0.0;
        if (!fit_ols_centered(all_pts, rtt_inliers, x0, y0, slope, intercept)) {
            return false;
        }

        std::vector<size_t> inliers = rtt_inliers;
        if (cfg_.enable_residual_reject && rtt_inliers.size() >= std::max<size_t>(cfg_.min_samples, 6U)) {
            std::vector<double> resids;
            resids.reserve(rtt_inliers.size());
            for (size_t k = 0; k < rtt_inliers.size(); ++k) {
                const Entry& e = all_pts[rtt_inliers[k]];
                long double pred = static_cast<long double>(y0) + static_cast<long double>(intercept) +
                                   static_cast<long double>(slope) *
                                       (static_cast<long double>(e.sample.mcu_ts_ns) - static_cast<long double>(x0));
                resids.push_back(static_cast<double>(static_cast<long double>(e.host_mid_ns) - pred));
            }
            double res_med = compute_median(resids);
            double res_mad = compute_mad(resids, res_med);
            double res_thr = std::max(static_cast<double>(cfg_.min_residual_slack_ns),
                                      cfg_.residual_mad_multiplier * 1.4826 * res_mad);

            std::vector<size_t> filtered;
            filtered.reserve(rtt_inliers.size());
            bool newest_rejected = false;
            for (size_t k = 0; k < rtt_inliers.size(); ++k) {
                if (std::fabs(resids[k] - res_med) <= res_thr) {
                    filtered.push_back(rtt_inliers[k]);
                } else if (rtt_inliers[k] == all_pts.size() - 1U) {
                    newest_rejected = true;
                }
            }
            if (newest_rejected && last_sample_status == ClockSampleStatus::ACCEPTED) {
                last_sample_status = ClockSampleStatus::RESIDUAL_OUTLIER;
            }
            if (filtered.size() >= cfg_.min_samples &&
                has_sufficient_span(all_pts, filtered, cfg_.min_span_ns)) {
                double slope2 = 1.0, intercept2 = 0.0;
                uint64_t x02 = 0, y02 = 0;
                if (fit_ols_centered(all_pts, filtered, x02, y02, slope2, intercept2)) {
                    inliers.swap(filtered);
                    x0 = x02;
                    y0 = y02;
                    slope = slope2;
                    intercept = intercept2;
                }
            }
        }

        // Fixed-offset baselines on the exact same inlier set.
        std::vector<double> offsets;
        offsets.reserve(inliers.size());
        long double off_sum = 0.0L;
        for (size_t k = 0; k < inliers.size(); ++k) {
            const Entry& e = all_pts[inliers[k]];
            long double off = static_cast<long double>(e.host_mid_ns) -
                              static_cast<long double>(e.sample.mcu_ts_ns);
            offsets.push_back(static_cast<double>(off));
            off_sum += off;
        }
        double off_mean = static_cast<double>(off_sum / static_cast<long double>(inliers.size()));
        double off_med = compute_median(offsets);

        long double sq_lin = 0.0L;
        long double sq_fix = 0.0L;
        for (size_t k = 0; k < inliers.size(); ++k) {
            const Entry& e = all_pts[inliers[k]];
            long double pred_l = static_cast<long double>(y0) + static_cast<long double>(intercept) +
                                 static_cast<long double>(slope) *
                                     (static_cast<long double>(e.sample.mcu_ts_ns) - static_cast<long double>(x0));
            long double rl = static_cast<long double>(e.host_mid_ns) - pred_l;
            long double rf = (static_cast<long double>(e.host_mid_ns) -
                              static_cast<long double>(e.sample.mcu_ts_ns)) -
                             static_cast<long double>(off_med);
            sq_lin += rl * rl;
            sq_fix += rf * rf;
        }

        model_.valid = true;
        model_.generation = current_gen_;
        model_.fit_epoch = fit_epoch_;
        model_.mcu_anchor_ns = x0;
        model_.host_anchor_ns = y0;
        model_.slope = slope;
        model_.intercept_ns = intercept;
        model_.fixed_offset_mean_ns = static_cast<int64_t>(std::llround(off_mean));
        model_.fixed_offset_median_ns = static_cast<int64_t>(std::llround(off_med));
        model_.rtt_median_ns = rtt_med;
        model_.rtt_threshold_ns = rtt_thr;
        model_.train_rms_linear_ns = std::sqrt(static_cast<double>(sq_lin / static_cast<long double>(inliers.size())));
        model_.train_rms_fixed_ns = std::sqrt(static_cast<double>(sq_fix / static_cast<long double>(inliers.size())));
        model_.samples_in_window = all_pts.size();
        model_.inlier_count = inliers.size();
        ++stats_.refit_count;
        return true;
    }

    ClockMapperConfig cfg_;
    std::deque<Entry> window_;
    ClockFitModel model_;
    ClockMapperStats stats_;
    bool has_generation_;
    uint32_t current_gen_;
    uint32_t fit_epoch_;
    bool has_last_mcu_;
    uint64_t last_mcu_ns_;
};

} // namespace sip

#endif // STEREO_IMU_PERCEPTION_CLOCK_MAPPER_HPP
