#include "infer_pipeline.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <thread>
#include <vector>

#define REQUIRE(cond)                                                              \
    do {                                                                           \
        if (!(cond)) {                                                             \
            std::cerr << "[FAIL] line " << __LINE__ << ": " #cond << "\n";         \
            std::exit(1);                                                          \
        }                                                                          \
    } while (0)

namespace {

typedef sip::InferJob<int> IntJob;

IntJob mk_job(uint32_t gen, uint32_t seq, uint64_t capture_ms, const char* src = "cam0") {
    IntJob j;
    j.meta.source = src;
    j.meta.generation = gen;
    j.meta.sequence = seq;
    j.meta.capture_ns = capture_ms * 1000000ULL;
    j.meta.decode_start_ns = j.meta.capture_ns;
    j.meta.decode_end_ns = j.meta.capture_ns + 2000000ULL; // 2 ms decode
    j.ts.capture_ns = j.meta.capture_ns;
    j.ts.decode_start_ns = j.meta.decode_start_ns;
    j.ts.decode_end_ns = j.meta.decode_end_ns;
    j.ts.enqueue_ns = j.meta.decode_end_ns;
    j.payload = static_cast<int>(seq);
    return j;
}

void test_drop_oldest_vs_drop_newest_and_id_preservation() {
    // DROP_OLDEST retains newest frames (seq 2, 3) when capacity=2
    sip::BoundedInferQueue<IntJob> q_old(2, sip::InferQueuePolicy::DROP_OLDEST);
    sip::FreshnessLedger l_old(100000000ULL);
    for (uint32_t i = 0; i < 4; ++i) {
        l_old.record_submitted();
        sip::PushResult<IntJob> pr = q_old.push(mk_job(2, i, 100 + i * 40, "left"));
        if (pr.evicted) {
            REQUIRE(pr.drop_outcome == sip::InferOutcome::DROPPED_QUEUE_OLDEST);
            l_old.record_drop(pr.drop_outcome);
        }
    }
    REQUIRE(q_old.max_depth() == 2);
    q_old.close();
    IntJob out;
    std::vector<uint32_t> kept_old;
    while (q_old.pop_wait(out)) {
        REQUIRE(out.meta.source == "left");
        REQUIRE(out.meta.generation == 2);
        kept_old.push_back(out.meta.sequence);
        out.ts.dequeue_ns = out.ts.enqueue_ns + 5000000ULL;
        out.ts.preprocess_end_ns = out.ts.dequeue_ns + 3000000ULL;
        out.ts.infer_end_ns = out.ts.preprocess_end_ns + 10000000ULL;
        out.ts.postprocess_end_ns = out.ts.infer_end_ns + 1000000ULL;
        out.ts.publish_ns = out.ts.postprocess_end_ns;
        REQUIRE(l_old.record_completion(out.ts) == sip::InferOutcome::PUBLISHED_FRESH);
    }
    REQUIRE(kept_old.size() == 2 && kept_old[0] == 2 && kept_old[1] == 3);
    REQUIRE(l_old.stats().dropped_queue_oldest == 2);
    REQUIRE(l_old.stats().conserved());

    // DROP_NEWEST retains oldest frames (seq 0, 1) when capacity=2
    sip::BoundedInferQueue<IntJob> q_new(2, sip::InferQueuePolicy::DROP_NEWEST);
    sip::FreshnessLedger l_new(100000000ULL);
    for (uint32_t i = 0; i < 4; ++i) {
        l_new.record_submitted();
        sip::PushResult<IntJob> pr = q_new.push(mk_job(2, i, 100 + i * 40, "left"));
        if (pr.evicted) {
            REQUIRE(pr.drop_outcome == sip::InferOutcome::DROPPED_QUEUE_NEWEST);
            l_new.record_drop(pr.drop_outcome);
        }
    }
    q_new.close();
    std::vector<uint32_t> kept_new;
    while (q_new.pop_wait(out)) {
        kept_new.push_back(out.meta.sequence);
        out.ts.dequeue_ns = out.ts.enqueue_ns + 5000000ULL;
        out.ts.preprocess_end_ns = out.ts.dequeue_ns + 3000000ULL;
        out.ts.infer_end_ns = out.ts.preprocess_end_ns + 10000000ULL;
        out.ts.postprocess_end_ns = out.ts.infer_end_ns + 1000000ULL;
        out.ts.publish_ns = out.ts.postprocess_end_ns;
        l_new.record_completion(out.ts);
    }
    REQUIRE(kept_new.size() == 2 && kept_new[0] == 0 && kept_new[1] == 1);
    REQUIRE(l_new.stats().dropped_queue_newest == 2);
    REQUIRE(l_new.stats().conserved());
    std::cout << "[PASS] test_drop_oldest_vs_drop_newest_and_id_preservation\n";
}

void test_freshness_gate_and_stage_breakdown() {
    sip::FreshnessLedger ledger(50000000ULL); // 50 ms freshness limit

    // Frame 0: fresh (2 + 5 + 3 + 10 + 1 = 21 ms)
    ledger.record_submitted();
    sip::StageTimestamps t0;
    t0.capture_ns = 1000000000ULL;
    t0.decode_start_ns = t0.capture_ns;
    t0.decode_end_ns = t0.capture_ns + 2000000ULL;
    t0.enqueue_ns = t0.decode_end_ns;
    t0.dequeue_ns = t0.enqueue_ns + 5000000ULL;
    t0.preprocess_end_ns = t0.dequeue_ns + 3000000ULL;
    t0.infer_end_ns = t0.preprocess_end_ns + 10000000ULL;
    t0.postprocess_end_ns = t0.infer_end_ns + 1000000ULL;
    t0.publish_ns = t0.postprocess_end_ns;
    REQUIRE(ledger.record_completion(t0) == sip::InferOutcome::PUBLISHED_FRESH);

    // Frame 1: stale (queue_wait=60 ms -> total 76 ms > 50 ms)
    ledger.record_submitted();
    sip::StageTimestamps t1 = t0;
    t1.dequeue_ns = t1.enqueue_ns + 60000000ULL;
    t1.preprocess_end_ns = t1.dequeue_ns + 3000000ULL;
    t1.infer_end_ns = t1.preprocess_end_ns + 10000000ULL;
    t1.postprocess_end_ns = t1.infer_end_ns + 1000000ULL;
    t1.publish_ns = t1.postprocess_end_ns;
    REQUIRE(ledger.record_completion(t1) == sip::InferOutcome::EXPIRED_STALE_OUTPUT);

    REQUIRE(ledger.stats().published_fresh == 1);
    REQUIRE(ledger.stats().expired_stale == 1);
    REQUIRE(ledger.stats().conserved());
    REQUIRE(std::fabs(ledger.decode_summary().mean_ms - 2.0) < 1e-6);
    REQUIRE(std::fabs(ledger.infer_summary().mean_ms - 10.0) < 1e-6);
    REQUIRE(std::fabs(ledger.e2e_age_summary().p50_ms - 21.0) < 1e-6);
    REQUIRE(std::fabs(ledger.e2e_age_summary().p99_ms - 76.0) < 1e-6);
    std::cout << "[PASS] test_freshness_gate_and_stage_breakdown\n";
}

void test_multithreaded_conservation_and_drain() {
    sip::BoundedInferQueue<IntJob> q(3, sip::InferQueuePolicy::DROP_OLDEST);
    sip::FreshnessLedger ledger(100000000ULL);
    const uint32_t total = 200;
    std::mutex ledger_mu;

    std::thread consumer([&]() {
        IntJob j;
        while (q.pop_wait(j)) {
            j.ts.dequeue_ns = j.ts.enqueue_ns + 1000000ULL;
            j.ts.preprocess_end_ns = j.ts.dequeue_ns + 1000000ULL;
            j.ts.infer_end_ns = j.ts.preprocess_end_ns + 2000000ULL;
            j.ts.postprocess_end_ns = j.ts.infer_end_ns + 500000ULL;
            j.ts.publish_ns = j.ts.postprocess_end_ns;
            std::lock_guard<std::mutex> lk(ledger_mu);
            ledger.record_completion(j.ts);
        }
    });

    for (uint32_t i = 0; i < total; ++i) {
        {
            std::lock_guard<std::mutex> lk(ledger_mu);
            ledger.record_submitted();
        }
        sip::PushResult<IntJob> pr = q.push(mk_job(1, i, i * 10));
        if (pr.evicted) {
            std::lock_guard<std::mutex> lk(ledger_mu);
            ledger.record_drop(pr.drop_outcome);
        }
    }

    std::vector<IntJob> rem;
    q.close_and_drain(rem);
    {
        std::lock_guard<std::mutex> lk(ledger_mu);
        for (size_t i = 0; i < rem.size(); ++i) {
            ledger.record_drop(sip::InferOutcome::SHUTDOWN_UNCONSUMED);
        }
    }
    consumer.join();

    REQUIRE(ledger.stats().submitted == total);
    REQUIRE(ledger.stats().conserved());
    std::cout << "[PASS] test_multithreaded_conservation_and_drain (fresh="
              << ledger.stats().published_fresh
              << ", drop_old=" << ledger.stats().dropped_queue_oldest
              << ", drain=" << ledger.stats().shutdown_unconsumed << ")\n";
}

} // namespace

int main() {
    test_drop_oldest_vs_drop_newest_and_id_preservation();
    test_freshness_gate_and_stage_breakdown();
    test_multithreaded_conservation_and_drain();
    std::cout << "ALL W14 INFER PIPELINE TESTS PASSED.\n";
    return 0;
}
