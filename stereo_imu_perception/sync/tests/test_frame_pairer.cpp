#include "frame_pairer.hpp"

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

sip::SyncFrame mk(sip::Side side, uint32_t gen, uint32_t seq, uint64_t stamp_ms,
                  uint64_t arrive_ms = 0, const char* clk = "monotonic", int64_t trig = -1) {
    sip::SyncFrame f;
    f.side = side;
    f.generation = gen;
    f.sequence = seq;
    f.trigger_id = trig;
    f.stamp_ns = stamp_ms * 1000000ULL;
    f.arrive_ns = (arrive_ms > 0 ? arrive_ms : stamp_ms) * 1000000ULL;
    f.clock_id = clk;
    return f;
}

void test_window_sweep_1_5_15_ms() {
    const uint64_t wins_ms[3] = {1, 5, 15};
    uint64_t paired_counts[3] = {0, 0, 0};

    for (int wi = 0; wi < 3; ++wi) {
        sip::PairerConfig cfg;
        cfg.max_window_ns = wins_ms[wi] * 1000000ULL;
        cfg.max_wait_ns = 40000000ULL;
        cfg.reorder_hold_ns = 10000000ULL;
        sip::FramePairer pairer(cfg);

        std::vector<sip::PairedResult> pairs;
        std::vector<sip::DroppedSyncEvent> drops;

        // 100 pairs with fixed +4 ms offset on right (plus 1 frame dropped on right)
        for (uint32_t i = 0; i < 100; ++i) {
            uint64_t t = 1000ULL + static_cast<uint64_t>(i) * 40ULL;
            pairer.push(mk(sip::Side::LEFT, 1, i, t), pairs, drops);
            if (i != 50) {
                pairer.push(mk(sip::Side::RIGHT, 1, i, t + 4ULL), pairs, drops);
            }
        }
        pairer.flush(pairs, drops);
        paired_counts[wi] = pairs.size();
        // Exact conservation: 2*pairs + drops == left_received + right_received
        REQUIRE(pairs.size() * 2 + drops.size() == 199);
    }
    REQUIRE(paired_counts[0] == 0);   // 1 ms rejects 4 ms offset
    REQUIRE(paired_counts[1] == 99);  // 5 ms accepts 4 ms offset
    REQUIRE(paired_counts[2] == 99);  // 15 ms accepts 4 ms offset
    std::cout << "[PASS] test_window_sweep_1_5_15_ms\n";
}

void test_duplicate_and_out_of_order() {
    sip::PairerConfig cfg;
    cfg.max_window_ns = 15000000ULL;
    cfg.max_wait_ns = 50000000ULL;
    cfg.reorder_hold_ns = 10000000ULL;
    sip::FramePairer pairer(cfg);

    std::vector<sip::PairedResult> pairs;
    std::vector<sip::DroppedSyncEvent> drops;

    // L(100) arrives, then R(106), then closer R(101) out of order, plus duplicate L(100)
    pairer.push(mk(sip::Side::LEFT, 1, 10, 100, 100), pairs, drops);
    pairer.push(mk(sip::Side::RIGHT, 1, 11, 106, 106), pairs, drops);
    pairer.push(mk(sip::Side::RIGHT, 1, 10, 101, 107), pairs, drops);
    pairer.push(mk(sip::Side::LEFT, 1, 10, 100, 108), pairs, drops); // duplicate!
    pairer.flush(pairs, drops);

    REQUIRE(pairs.size() == 1);
    REQUIRE(pairs[0].left.sequence == 10);
    REQUIRE(pairs[0].right.sequence == 10); // beat R(11) at 106 ms!
    REQUIRE(pairs[0].delta_ns == 1000000LL);
    REQUIRE(pairer.stats().dropped_duplicate == 1);
    REQUIRE(pairer.stats().dropped_wait_timeout == 1); // L(10) consumed by closer R(10), so R(11) has no partner
    std::cout << "[PASS] test_duplicate_and_out_of_order\n";
}

void test_generation_reset_and_clock_mismatch() {
    sip::PairerConfig cfg;
    cfg.max_window_ns = 15000000ULL;
    cfg.max_wait_ns = 50000000ULL;
    sip::FramePairer pairer(cfg);

    std::vector<sip::PairedResult> pairs;
    std::vector<sip::DroppedSyncEvent> drops;

    // Mismatched clock domain must be dropped immediately
    pairer.push(mk(sip::Side::LEFT, 1, 0, 100, 100, "realtime"), pairs, drops);
    REQUIRE(pairer.stats().dropped_wrong_clock == 1);

    // Unmatched old-gen frames waiting
    pairer.push(mk(sip::Side::LEFT, 1, 1, 100), pairs, drops);
    pairer.push(mk(sip::Side::LEFT, 1, 2, 140), pairs, drops);
    REQUIRE(pairer.pending_left() == 2);

    // Device restart bumps generation 1 -> 2: flushes both pending gen-1 frames
    pairer.push(mk(sip::Side::LEFT, 2, 0, 200), pairs, drops);
    REQUIRE(pairer.stats().generation_resets == 1);
    REQUIRE(pairer.stats().dropped_gen_flush == 2);

    // Late old-gen frame rejected immediately
    pairer.push(mk(sip::Side::RIGHT, 1, 1, 101), pairs, drops);
    REQUIRE(pairer.stats().dropped_gen_flush == 3);

    // New gen pairs cleanly
    pairer.push(mk(sip::Side::RIGHT, 2, 0, 202), pairs, drops);
    pairer.flush(pairs, drops);
    REQUIRE(pairs.size() == 1);
    REQUIRE(pairs[0].left.generation == 2 && pairs[0].right.generation == 2);
    REQUIRE(pairs[0].delta_ns == 2000000LL);
    std::cout << "[PASS] test_generation_reset_and_clock_mismatch\n";
}

void test_wait_timeout_and_trigger_priority() {
    sip::PairerConfig cfg;
    cfg.max_window_ns = 15000000ULL;
    cfg.max_wait_ns = 50000000ULL;
    cfg.prefer_trigger_id = true;
    sip::FramePairer pairer(cfg);

    std::vector<sip::PairedResult> pairs;
    std::vector<sip::DroppedSyncEvent> drops;

    // Silent right side -> left times out once latest_time exceeds stamp + max_wait
    pairer.push(mk(sip::Side::LEFT, 1, 0, 100, 100), pairs, drops);
    pairer.push(mk(sip::Side::LEFT, 1, 1, 160, 160), pairs, drops);
    REQUIRE(pairer.stats().dropped_wait_timeout == 1);

    // Hardware trigger_id match beats closer unrelated timestamp
    pairer.push(mk(sip::Side::LEFT, 1, 2, 200, 200, "monotonic", 42), pairs, drops);
    pairer.push(mk(sip::Side::RIGHT, 1, 1, 201, 201, "monotonic", 43), pairs, drops); // closer but wrong trig
    pairer.push(mk(sip::Side::RIGHT, 1, 2, 208, 208, "monotonic", 42), pairs, drops); // exact trig match!
    pairer.flush(pairs, drops);

    REQUIRE(pairs.size() == 1);
    REQUIRE(pairs[0].by_trigger_id);
    REQUIRE(pairs[0].left.trigger_id == 42 && pairs[0].right.trigger_id == 42);
    REQUIRE(pairs[0].delta_ns == 8000000LL);
    std::cout << "[PASS] test_wait_timeout_and_trigger_priority\n";
}

void test_pending_queue_overflow() {
    sip::PairerConfig cfg;
    cfg.max_pending_per_side = 3;
    cfg.max_wait_ns = 1000000000ULL;
    sip::FramePairer pairer(cfg);

    std::vector<sip::PairedResult> pairs;
    std::vector<sip::DroppedSyncEvent> drops;
    for (uint32_t i = 0; i < 6; ++i) {
        pairer.push(mk(sip::Side::LEFT, 1, i, 100 + i * 30), pairs, drops);
    }
    REQUIRE(pairer.stats().dropped_queue_overflow == 3);
    REQUIRE(pairer.pending_left() == 3);
    pairer.flush(pairs, drops);
    REQUIRE(pairer.stats().total_dropped() == 6);
    std::cout << "[PASS] test_pending_queue_overflow\n";
}

} // namespace

int main() {
    test_window_sweep_1_5_15_ms();
    test_duplicate_and_out_of_order();
    test_generation_reset_and_clock_mismatch();
    test_wait_timeout_and_trigger_priority();
    test_pending_queue_overflow();
    std::cout << "ALL W04 FRAME PAIRER TESTS PASSED.\n";
    return 0;
}
