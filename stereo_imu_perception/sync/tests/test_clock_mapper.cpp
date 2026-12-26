#include "clock_mapper.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

#define REQUIRE(cond)                                                              \
    do {                                                                           \
        if (!(cond)) {                                                             \
            std::cerr << "[FAIL] line " << __LINE__ << ": " #cond << "\n";         \
            std::exit(1);                                                          \
        }                                                                          \
    } while (0)

namespace {

sip::ClockSample make_sample(uint32_t gen,
                             uint64_t seq,
                             uint64_t host_mid_ns,
                             uint64_t mcu_ts_ns,
                             uint64_t rtt_ns,
                             double up_frac = 0.5) {
    sip::ClockSample s;
    s.generation = gen;
    s.seq = seq;
    uint64_t up = static_cast<uint64_t>(std::llround(up_frac * static_cast<double>(rtt_ns)));
    s.host_tx_ns = host_mid_ns - up;
    s.host_rx_ns = s.host_tx_ns + rtt_ns;
    s.mcu_ts_ns = mcu_ts_ns;
    return s;
}

void test_exact_linear_and_drift_ppm() {
    sip::ClockMapperConfig cfg;
    cfg.min_samples = 4;
    cfg.min_span_ns = 1000000000ULL;
    sip::ClockMapper mapper(cfg);

    const double true_ppm = 50.0;
    const double a_true = 1.0 + true_ppm * 1.0e-6;
    const uint64_t host0 = 10000000000000ULL; // 10,000 s uptime to stress cancellation
    const uint64_t mcu0 = 1500000000ULL;

    for (uint64_t i = 0; i < 40; ++i) {
        uint64_t dt_host = i * 2500000000ULL; // 2.5 s -> 97.5 s span
        uint64_t dt_mcu = static_cast<uint64_t>(std::llround(static_cast<double>(dt_host) / a_true));
        sip::ClockUpdateResult r = mapper.observe(
            make_sample(1, i, host0 + dt_host, mcu0 + dt_mcu, 600000ULL));
        REQUIRE(r.status == sip::ClockSampleStatus::ACCEPTED);
    }

    REQUIRE(mapper.is_fitted());
    REQUIRE(std::fabs(mapper.model().drift_ppm() - true_ppm) < 1.0e-2);

    // Extrapolate to +200 s and confirm sub-microsecond accuracy
    uint64_t dt_host_test = 200000000000ULL;
    uint64_t dt_mcu_test = static_cast<uint64_t>(std::llround(static_cast<double>(dt_host_test) / a_true));
    uint64_t pred = 0;
    REQUIRE(mapper.map_mcu_to_host(1, mcu0 + dt_mcu_test, pred));
    double err_ns = std::fabs(static_cast<double>(pred) - static_cast<double>(host0 + dt_host_test));
    REQUIRE(err_ns < 1000.0);
    std::cout << "[PASS] test_exact_linear_and_drift_ppm (drift="
              << mapper.model().drift_ppm() << " ppm, err=" << err_ns << " ns)\n";
}

void test_long_rtt_and_asymmetric_outlier_rejection() {
    sip::ClockMapperConfig cfg;
    cfg.max_rtt_ns = 5000000ULL;
    cfg.min_samples = 6;
    cfg.min_span_ns = 1000000000ULL;
    sip::ClockMapper mapper(cfg);

    const double true_ppm = 35.0;
    const double a_true = 1.0 + true_ppm * 1.0e-6;
    const uint64_t host0 = 500000000000ULL;
    const uint64_t mcu0 = 10000000000ULL;

    for (uint64_t i = 0; i < 60; ++i) {
        uint64_t dt_host = i * 1000000000ULL;
        uint64_t dt_mcu = static_cast<uint64_t>(std::llround(static_cast<double>(dt_host) / a_true));
        sip::ClockSample s;
        if (i == 15 || i == 30) {
            s = make_sample(1, i, host0 + dt_host, mcu0 + dt_mcu, 25000000ULL, 0.85); // hard >5 ms RTT
        } else if (i == 22 || i == 42) {
            s = make_sample(1, i, host0 + dt_host, mcu0 + dt_mcu, 3200000ULL, 0.85); // soft RTT spike
        } else if (i == 48) {
            // Normal-looking RTT, pure asymmetric offset error (1.2 ms bias)
            s = make_sample(1, i, host0 + dt_host + 1200000ULL, mcu0 + dt_mcu, 650000ULL, 0.5);
        } else {
            uint64_t jitter = (i % 3 == 0) ? 40000ULL : 0ULL;
            s = make_sample(1, i, host0 + dt_host, mcu0 + dt_mcu, 600000ULL + jitter, 0.5);
        }
        sip::ClockUpdateResult r = mapper.observe(s);
        if (i == 15 || i == 30) REQUIRE(r.status == sip::ClockSampleStatus::RTT_EXCEEDS_MAX);
        if (i == 22 || i == 42) REQUIRE(r.status == sip::ClockSampleStatus::RTT_OUTLIER_SPIKE);
        if (i == 48) REQUIRE(r.status == sip::ClockSampleStatus::RESIDUAL_OUTLIER);
    }

    REQUIRE(mapper.stats().rejected_rtt_max == 2);
    REQUIRE(mapper.stats().rejected_rtt_outlier == 2);
    REQUIRE(mapper.stats().rejected_residual_outlier >= 1);
    REQUIRE(std::fabs(mapper.model().drift_ppm() - true_ppm) < 0.5);
    std::cout << "[PASS] test_long_rtt_and_asymmetric_outlier_rejection (drift="
              << mapper.model().drift_ppm() << " ppm)\n";
}

void test_fixed_offset_vs_linear_heldout() {
    sip::ClockMapperConfig cfg;
    cfg.max_rtt_ns = 5000000ULL;
    cfg.min_samples = 6;
    cfg.min_span_ns = 1000000000ULL;
    sip::ClockMapper mapper(cfg);

    const double true_ppm = 40.0;
    const double a_true = 1.0 + true_ppm * 1.0e-6;
    const uint64_t host0 = 1000000000000ULL;
    const uint64_t mcu0 = 5000000000ULL;

    // Train on 0..120 s
    for (uint64_t i = 0; i < 120; ++i) {
        uint64_t dt_host = i * 1000000000ULL;
        uint64_t dt_mcu = static_cast<uint64_t>(std::llround(static_cast<double>(dt_host) / a_true));
        mapper.observe(make_sample(1, i, host0 + dt_host, mcu0 + dt_mcu, 800000ULL));
    }
    REQUIRE(mapper.is_fitted());

    // Independent held-out test on 120..360 s
    std::vector<double> err_lin_ms, err_fix_ms;
    for (uint64_t i = 120; i < 360; ++i) {
        uint64_t dt_host = i * 1000000000ULL;
        uint64_t dt_mcu = static_cast<uint64_t>(std::llround(static_cast<double>(dt_host) / a_true));
        sip::ClockSample s = make_sample(1, i, host0 + dt_host, mcu0 + dt_mcu, 800000ULL);
        double rl = 0.0, rf = 0.0;
        REQUIRE(mapper.residual_linear_ns(s, rl));
        REQUIRE(mapper.residual_fixed_ns(s, rf, true));
        err_lin_ms.push_back(std::fabs(rl) / 1.0e6);
        err_fix_ms.push_back(std::fabs(rf) / 1.0e6);
    }
    sip::ErrorSummaryStats sl = sip::summarize_abs_errors(err_lin_ms);
    sip::ErrorSummaryStats sf = sip::summarize_abs_errors(err_fix_ms);
    // Fixed offset median centered at ~60 s drifts ~12 ms by 360 s!
    REQUIRE(sf.max_val > 10.0);
    REQUIRE(sl.p99 < 0.05);
    std::cout << "[PASS] test_fixed_offset_vs_linear_heldout (fixed_max="
              << sf.max_val << " ms vs lin_p99=" << sl.p99 << " ms)\n";
}

void test_generation_reset_and_stale_rejection() {
    sip::ClockMapperConfig cfg;
    cfg.min_samples = 4;
    cfg.min_span_ns = 1000000000ULL;
    sip::ClockMapper mapper(cfg);

    const double a1 = 1.0 + 40.0e-6;
    const double a2 = 1.0 - 25.0e-6;
    for (uint64_t i = 0; i < 20; ++i) {
        uint64_t dt = i * 1000000000ULL;
        mapper.observe(make_sample(1, i, 1000000000000ULL + dt,
                                   20000000000ULL + static_cast<uint64_t>(std::llround(static_cast<double>(dt) / a1)), 600000ULL));
    }
    REQUIRE(mapper.is_fitted());
    REQUIRE(mapper.current_generation() == 1);

    // MCU reboot bumps generation 1 -> 2 and resets mcu_ts to near 0
    sip::ClockUpdateResult r0 = mapper.observe(
        make_sample(2, 0, 1050000000000ULL, 100000000ULL, 600000ULL));
    REQUIRE(r0.triggered_reset);
    REQUIRE(!mapper.is_fitted());
    REQUIRE(mapper.current_generation() == 2);
    REQUIRE(mapper.stats().generation_resets == 1);

    // Stale generation-1 sample must be rejected without touching state
    sip::ClockUpdateResult stale = mapper.observe(
        make_sample(1, 21, 1051000000000ULL, 71000000000ULL, 600000ULL));
    REQUIRE(stale.status == sip::ClockSampleStatus::STALE_GENERATION);
    REQUIRE(mapper.stats().rejected_stale_gen == 1);

    uint64_t out = 0;
    REQUIRE(!mapper.map_mcu_to_host(1, 5000000000ULL, out));

    // Refit cleanly on generation 2
    for (uint64_t i = 1; i < 20; ++i) {
        uint64_t dt = i * 1000000000ULL;
        mapper.observe(make_sample(2, i, 1050000000000ULL + dt,
                                   100000000ULL + static_cast<uint64_t>(std::llround(static_cast<double>(dt) / a2)), 600000ULL));
    }
    REQUIRE(mapper.is_fitted());
    REQUIRE(mapper.map_mcu_to_host(2, 2000000000ULL, out));
    REQUIRE(!mapper.map_mcu_to_host(1, 2000000000ULL, out));
    REQUIRE(std::fabs(mapper.model().drift_ppm() - (-25.0)) < 0.1);
    std::cout << "[PASS] test_generation_reset_and_stale_rejection (gen2 drift="
              << mapper.model().drift_ppm() << " ppm)\n";
}

void test_backward_mcu_jump_auto_reset() {
    sip::ClockMapperConfig cfg;
    cfg.min_samples = 4;
    cfg.min_span_ns = 1000000000ULL;
    cfg.detect_backward_mcu_reset = true;
    sip::ClockMapper mapper(cfg);

    for (uint64_t i = 0; i < 10; ++i) {
        uint64_t dt = i * 1000000000ULL;
        mapper.observe(make_sample(1, i, 200000000000ULL + dt, 50000000000ULL + dt, 500000ULL));
    }
    REQUIRE(mapper.is_fitted());

    // Firmware rebooted without incrementing generation: mcu_ts dropped 59 s -> 1 s
    sip::ClockUpdateResult r = mapper.observe(
        make_sample(1, 0, 215000000000ULL, 1000000000ULL, 500000ULL));
    REQUIRE(r.triggered_reset);
    REQUIRE(!mapper.is_fitted());
    REQUIRE(mapper.stats().backward_mcu_resets == 1);
    REQUIRE(mapper.fit_epoch() == 2);

    for (uint64_t i = 1; i < 10; ++i) {
        uint64_t dt = i * 1000000000ULL;
        mapper.observe(make_sample(1, i, 215000000000ULL + dt, 1000000000ULL + dt, 500000ULL));
    }
    REQUIRE(mapper.is_fitted());
    REQUIRE(std::fabs(mapper.model().drift_ppm()) < 0.1);
    std::cout << "[PASS] test_backward_mcu_jump_auto_reset\n";
}

void test_invalid_order_insufficient_span_and_window_cap() {
    sip::ClockMapperConfig cfg;
    cfg.min_samples = 4;
    cfg.min_span_ns = 2000000000ULL;
    cfg.window_size = 8;
    sip::ClockMapper mapper(cfg);

    sip::ClockSample bad;
    bad.generation = 1;
    bad.host_tx_ns = 1000000000ULL;
    bad.host_rx_ns = 900000000ULL; // rx < tx
    bad.mcu_ts_ns = 500000000ULL;
    REQUIRE(mapper.observe(bad).status == sip::ClockSampleStatus::INVALID_ORDER);
    REQUIRE(mapper.stats().rejected_invalid_order == 1);

    // 5 samples spanning only 0.8 s (< 2.0 s min_span)
    for (uint64_t i = 0; i < 5; ++i) {
        uint64_t dt = i * 200000000ULL;
        mapper.observe(make_sample(1, i, 100000000000ULL + dt, 1000000000ULL + dt, 400000ULL));
    }
    REQUIRE(!mapper.is_fitted());
    uint64_t out = 0;
    REQUIRE(!mapper.map_mcu_to_host(1, 1000000000ULL, out));

    // Push more samples spanning >2 s and verify rolling window cap = 8
    for (uint64_t i = 5; i < 20; ++i) {
        uint64_t dt = i * 500000000ULL;
        mapper.observe(make_sample(1, i, 100000000000ULL + dt, 1000000000ULL + dt, 400000ULL));
    }
    REQUIRE(mapper.is_fitted());
    REQUIRE(mapper.window_count() == 8);
    std::cout << "[PASS] test_invalid_order_insufficient_span_and_window_cap\n";
}

} // namespace

int main() {
    test_exact_linear_and_drift_ppm();
    test_long_rtt_and_asymmetric_outlier_rejection();
    test_fixed_offset_vs_linear_heldout();
    test_generation_reset_and_stale_rejection();
    test_backward_mcu_jump_auto_reset();
    test_invalid_order_insufficient_span_and_window_cap();
    std::cout << "ALL W08 CLOCK MAPPER TESTS PASSED.\n";
    return 0;
}
