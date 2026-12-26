#include "clock_mapper.hpp"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace {

struct TraceRow {
    sip::ClockSample sample;
    std::string segment;  // "gen1_train", "gen1_test", "gen2_train", "gen2_test", or "train"/"test"
    std::string injected_note;
    sip::ClockSampleStatus status = sip::ClockSampleStatus::ACCEPTED;
    bool has_pred = false;
    double res_linear_ms = 0.0;
    double res_fixed_ms = 0.0;
};

struct CliArgs {
    bool simulate = false;
    std::string input_csv;
    std::string out_csv;
    std::string out_json;
    double train_ratio = 0.4;
    uint64_t max_rtt_us = 5000;
    double drift1_ppm = 45.0;
    double drift2_ppm = -32.0;
    uint32_t seed = 20261226;
};

bool parse_u64(const std::string& s, uint64_t& out) {
    char* end = nullptr;
    unsigned long long v = std::strtoull(s.c_str(), &end, 10);
    if (!end || *end != '\0') return false;
    out = static_cast<uint64_t>(v);
    return true;
}

bool parse_args(int argc, char** argv, CliArgs& args) {
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](const char* opt) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << opt << "\n";
                std::exit(2);
            }
            return std::string(argv[++i]);
        };
        if (a == "--simulate") {
            args.simulate = true;
        } else if (a == "--input-csv") {
            args.input_csv = need("--input-csv");
        } else if (a == "--out-csv") {
            args.out_csv = need("--out-csv");
        } else if (a == "--out-json") {
            args.out_json = need("--out-json");
        } else if (a == "--train-ratio") {
            args.train_ratio = std::strtod(need("--train-ratio").c_str(), nullptr);
        } else if (a == "--max-rtt-us") {
            if (!parse_u64(need("--max-rtt-us"), args.max_rtt_us)) return false;
        } else if (a == "--drift1-ppm") {
            args.drift1_ppm = std::strtod(need("--drift1-ppm").c_str(), nullptr);
        } else if (a == "--drift2-ppm") {
            args.drift2_ppm = std::strtod(need("--drift2-ppm").c_str(), nullptr);
        } else if (a == "--seed") {
            args.seed = static_cast<uint32_t>(std::strtoul(need("--seed").c_str(), nullptr, 10));
        } else {
            std::cerr << "Unknown option: " << a << "\n";
            return false;
        }
    }
    if (args.simulate == !args.input_csv.empty()) {
        std::cerr << "Specify exactly one of --simulate or --input-csv\n";
        return false;
    }
    if (args.out_csv.empty() || args.out_json.empty()) {
        std::cerr << "Both --out-csv and --out-json are required\n";
        return false;
    }
    return true;
}

std::vector<TraceRow> generate_simulated_traces(const CliArgs& args) {
    std::vector<TraceRow> rows;
    std::mt19937 rng(args.seed);
    std::normal_distribution<double> rtt_jitter(0.0, 55000.0);    // 55 us std
    std::normal_distribution<double> mcu_jitter(0.0, 12000.0);    // 12 us timestamp jitter
    std::uniform_real_distribution<double> uni(0.0, 1.0);
    std::uniform_real_distribution<double> spike_hard(8000000.0, 35000000.0);
    std::uniform_real_distribution<double> spike_soft(1200000.0, 3800000.0);
    std::uniform_real_distribution<double> asym_spike(1800000.0, 3200000.0);

    const uint64_t host_epoch_ns = 1000000000000ULL; // 1000 s monotonic uptime (tests cancellation)
    const uint64_t step_ns = 500000000ULL;           // 2 Hz probes (0.5 s spacing)
    const double base_rtt_ns = 800000.0;             // 0.8 ms nominal UART/USB RTT

    auto emit_gen = [&](uint32_t gen, double drift_ppm, uint64_t start_host_offset_ns,
                        uint64_t mcu_start_ns, size_t n_train, size_t n_test,
                        const char* train_name, const char* test_name) {
        double a_true = 1.0 + drift_ppm * 1.0e-6;
        uint64_t host_base = host_epoch_ns + start_host_offset_ns;
        size_t total = n_train + n_test;
        for (size_t i = 0; i < total; ++i) {
            TraceRow tr;
            tr.sample.generation = gen;
            tr.sample.seq = static_cast<uint64_t>(i);
            tr.segment = (i < n_train) ? train_name : test_name;

            double true_elapsed = static_cast<double>(i) * static_cast<double>(step_ns);
            // host_mid = host_base + true_elapsed; mcu_ts = mcu_start + true_elapsed / a_true
            double host_mid_true = static_cast<double>(host_base) + true_elapsed;
            double mcu_ts = static_cast<double>(mcu_start_ns) + true_elapsed / a_true + mcu_jitter(rng);
            if (mcu_ts < 0.0) mcu_ts = 0.0;

            double rtt = std::max(300000.0, base_rtt_ns + rtt_jitter(rng));
            double up_frac = 0.5;
            tr.injected_note = "clean";

            double u = uni(rng);
            if (i >= 10 && u < 0.05) {
                rtt = spike_hard(rng);
                up_frac = 0.82;
                tr.injected_note = "hard_rtt_spike";
            } else if (i >= 10 && u < 0.10) {
                rtt = spike_soft(rng);
                up_frac = 0.80;
                tr.injected_note = "soft_rtt_spike";
            } else if (i >= 12 && u < 0.13) {
                // Asymmetric delay with RTT slightly below hard cap
                double extra = asym_spike(rng);
                rtt = base_rtt_ns + extra;
                up_frac = 0.94;
                tr.injected_note = "asym_delay";
            }

            double tx = host_mid_true - up_frac * rtt;
            double rx = tx + rtt;
            tr.sample.host_tx_ns = static_cast<uint64_t>(std::llround(tx));
            tr.sample.mcu_ts_ns = static_cast<uint64_t>(std::llround(mcu_ts));
            tr.sample.host_rx_ns = static_cast<uint64_t>(std::llround(rx));
            rows.push_back(tr);
        }
    };

    // Gen 1: 0..120 s train (240 probes), 120..360 s held-out test (480 probes)
    emit_gen(1, args.drift1_ppm, 0ULL, 25000000000ULL, 240, 480, "gen1_train", "gen1_test");
    // Gen 2 (MCU reset at host +360 s): MCU clock drops to 0, drift changes, 40 s train + 140 s test
    emit_gen(2, args.drift2_ppm, 360000000000ULL, 500000000ULL, 80, 280, "gen2_train", "gen2_test");
    return rows;
}

std::vector<TraceRow> load_csv(const std::string& path, double train_ratio) {
    std::ifstream ifs(path.c_str());
    if (!ifs.is_open()) {
        std::cerr << "Failed to open input CSV: " << path << "\n";
        std::exit(1);
    }
    std::vector<TraceRow> rows;
    std::string line;
    bool first = true;
    while (std::getline(ifs, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) {
            line.pop_back();
        }
        if (line.empty()) continue;
        if (first && line.find("generation") != std::string::npos) {
            first = false;
            continue;
        }
        first = false;
        std::stringstream ss(line);
        std::string tok;
        std::vector<std::string> cols;
        while (std::getline(ss, tok, ',')) cols.push_back(tok);
        if (cols.size() < 5) continue;
        TraceRow tr;
        tr.sample.generation = static_cast<uint32_t>(std::strtoul(cols[0].c_str(), nullptr, 10));
        parse_u64(cols[1], tr.sample.seq);
        parse_u64(cols[2], tr.sample.host_tx_ns);
        parse_u64(cols[3], tr.sample.mcu_ts_ns);
        parse_u64(cols[4], tr.sample.host_rx_ns);
        tr.injected_note = (cols.size() > 5) ? cols[5] : "real";
        rows.push_back(tr);
    }
    size_t n_train = static_cast<size_t>(static_cast<double>(rows.size()) * train_ratio);
    for (size_t i = 0; i < rows.size(); ++i) {
        rows[i].segment = (i < n_train) ? "train" : "test";
    }
    return rows;
}

void write_stats_json(std::ostream& os, const char* key, const sip::ErrorSummaryStats& st) {
    os << "    \"" << key << "\": {"
       << "\"count\": " << st.count
       << ", \"mean_ms\": " << st.mean
       << ", \"rmse_ms\": " << st.rmse
       << ", \"p50_ms\": " << st.p50
       << ", \"p95_ms\": " << st.p95
       << ", \"p99_ms\": " << st.p99
       << ", \"max_ms\": " << st.max_val
       << "}";
}

void write_model_json(std::ostream& os, const char* key, const sip::ClockFitModel& m) {
    os << "    \"" << key << "\": {"
       << "\"valid\": " << (m.valid ? "true" : "false")
       << ", \"generation\": " << m.generation
       << ", \"slope\": " << std::setprecision(12) << m.slope
       << ", \"drift_ppm\": " << std::setprecision(6) << m.drift_ppm()
       << ", \"fixed_offset_median_ns\": " << m.fixed_offset_median_ns
       << ", \"fixed_offset_mean_ns\": " << m.fixed_offset_mean_ns
       << ", \"rtt_median_us\": " << (m.rtt_median_ns / 1000.0)
       << ", \"rtt_threshold_us\": " << (m.rtt_threshold_ns / 1000.0)
       << ", \"samples_in_window\": " << m.samples_in_window
       << ", \"inlier_count\": " << m.inlier_count
       << "}";
}

} // namespace

int main(int argc, char** argv) {
    CliArgs args;
    if (!parse_args(argc, argv, args)) return 2;

    std::vector<TraceRow> rows = args.simulate
                                     ? generate_simulated_traces(args)
                                     : load_csv(args.input_csv, args.train_ratio);
    if (rows.empty()) {
        std::cerr << "No clock samples loaded.\n";
        return 1;
    }

    sip::ClockMapperConfig cfg;
    cfg.max_rtt_ns = args.max_rtt_us * 1000ULL;
    cfg.window_size = 512;
    cfg.min_samples = 6;
    cfg.min_span_ns = 1000000000ULL; // 1 s
    sip::ClockMapper mapper(cfg);

    sip::ClockFitModel gen1_model;
    sip::ClockFitModel gen2_model;
    std::vector<double> g1_test_lin, g1_test_fix;
    std::vector<double> g2_test_lin, g2_test_fix;
    size_t g1_test_rtt_rejected = 0, g2_test_rtt_rejected = 0;

    for (size_t i = 0; i < rows.size(); ++i) {
        TraceRow& tr = rows[i];
        bool is_test = (tr.segment == "gen1_test" || tr.segment == "gen2_test" || tr.segment == "test");
        if (!is_test) {
            sip::ClockUpdateResult ur = mapper.observe(tr.sample);
            tr.status = ur.status;
            double rl = 0.0, rf = 0.0;
            if (mapper.residual_linear_ns(tr.sample, rl) &&
                mapper.residual_fixed_ns(tr.sample, rf, true)) {
                tr.has_pred = true;
                tr.res_linear_ms = rl / 1.0e6;
                tr.res_fixed_ms = rf / 1.0e6;
            }
            if (tr.segment == "gen1_train" || tr.segment == "train") {
                gen1_model = mapper.model();
            } else if (tr.segment == "gen2_train") {
                gen2_model = mapper.model();
            }
        } else {
            // Freeze model strictly on held-out test segments (zero leakage!).
            tr.status = mapper.classify_sample(tr.sample);
            double rl = 0.0, rf = 0.0;
            if (mapper.residual_linear_ns(tr.sample, rl) &&
                mapper.residual_fixed_ns(tr.sample, rf, true)) {
                tr.has_pred = true;
                tr.res_linear_ms = rl / 1.0e6;
                tr.res_fixed_ms = rf / 1.0e6;
                if (tr.status == sip::ClockSampleStatus::ACCEPTED) {
                    if (tr.segment == "gen2_test") {
                        g2_test_lin.push_back(std::fabs(tr.res_linear_ms));
                        g2_test_fix.push_back(std::fabs(tr.res_fixed_ms));
                    } else {
                        g1_test_lin.push_back(std::fabs(tr.res_linear_ms));
                        g1_test_fix.push_back(std::fabs(tr.res_fixed_ms));
                    }
                } else {
                    if (tr.segment == "gen2_test") ++g2_test_rtt_rejected;
                    else ++g1_test_rtt_rejected;
                }
            }
        }
    }

    std::ofstream ofs(args.out_csv.c_str());
    if (!ofs.is_open()) {
        std::cerr << "Failed to write CSV: " << args.out_csv << "\n";
        return 1;
    }
    ofs << "segment,generation,seq,host_tx_ns,mcu_ts_ns,host_rx_ns,rtt_us,status,injected,has_pred,res_fixed_ms,res_linear_ms\n";
    ofs << std::fixed << std::setprecision(6);
    for (size_t i = 0; i < rows.size(); ++i) {
        const TraceRow& tr = rows[i];
        ofs << tr.segment << ","
            << tr.sample.generation << ","
            << tr.sample.seq << ","
            << tr.sample.host_tx_ns << ","
            << tr.sample.mcu_ts_ns << ","
            << tr.sample.host_rx_ns << ","
            << (static_cast<double>(tr.sample.rtt_ns()) / 1000.0) << ","
            << sip::clock_sample_status_str(tr.status) << ","
            << tr.injected_note << ","
            << (tr.has_pred ? 1 : 0) << ","
            << tr.res_fixed_ms << ","
            << tr.res_linear_ms << "\n";
    }
    ofs.close();

    sip::ErrorSummaryStats s1_lin = sip::summarize_abs_errors(g1_test_lin);
    sip::ErrorSummaryStats s1_fix = sip::summarize_abs_errors(g1_test_fix);
    sip::ErrorSummaryStats s2_lin = sip::summarize_abs_errors(g2_test_lin);
    sip::ErrorSummaryStats s2_fix = sip::summarize_abs_errors(g2_test_fix);
    const sip::ClockMapperStats& st = mapper.stats();

    std::ofstream jfs(args.out_json.c_str());
    if (!jfs.is_open()) {
        std::cerr << "Failed to write JSON: " << args.out_json << "\n";
        return 1;
    }
    jfs << std::fixed << std::setprecision(6);
    jfs << "{\n";
    jfs << "  \"mode\": \"" << (args.simulate ? "simulated" : "replay_csv") << "\",\n";
    jfs << "  \"total_samples\": " << rows.size() << ",\n";
    jfs << "  \"drift1_injected_ppm\": " << args.drift1_ppm << ",\n";
    jfs << "  \"drift2_injected_ppm\": " << args.drift2_ppm << ",\n";
    jfs << "  \"mapper_stats\": {"
        << "\"generation_resets\": " << st.generation_resets
        << ", \"backward_mcu_resets\": " << st.backward_mcu_resets
        << ", \"rejected_rtt_max\": " << st.rejected_rtt_max
        << ", \"rejected_rtt_outlier\": " << st.rejected_rtt_outlier
        << ", \"rejected_residual_outlier\": " << st.rejected_residual_outlier
        << ", \"rejected_stale_gen\": " << st.rejected_stale_gen
        << ", \"gen1_test_rtt_rejected\": " << g1_test_rtt_rejected
        << ", \"gen2_test_rtt_rejected\": " << g2_test_rtt_rejected
        << "},\n";
    jfs << "  \"models\": {\n";
    write_model_json(jfs, "gen1", gen1_model);
    jfs << ",\n";
    write_model_json(jfs, "gen2", gen2_model);
    jfs << "\n  },\n";
    jfs << "  \"heldout_errors\": {\n";
    write_stats_json(jfs, "gen1_fixed", s1_fix);
    jfs << ",\n";
    write_stats_json(jfs, "gen1_linear", s1_lin);
    jfs << ",\n";
    write_stats_json(jfs, "gen2_fixed", s2_fix);
    jfs << ",\n";
    write_stats_json(jfs, "gen2_linear", s2_lin);
    jfs << "\n  }\n";
    jfs << "}\n";
    jfs.close();

    std::cout << std::fixed << std::setprecision(4)
              << "[W08] mode=" << (args.simulate ? "simulated" : "replay_csv")
              << " samples=" << rows.size()
              << " resets=" << st.generation_resets << "\n"
              << "  gen1 fit: drift=" << gen1_model.drift_ppm() << " ppm"
              << " inliers=" << gen1_model.inlier_count << "/" << gen1_model.samples_in_window
              << " | test fixed p99=" << s1_fix.p99 << " ms (max=" << s1_fix.max_val << ")"
              << " vs linear p99=" << s1_lin.p99 << " ms (max=" << s1_lin.max_val
              << ", N=" << s1_lin.count << ")\n";
    if (gen2_model.valid) {
        std::cout << "  gen2 fit: drift=" << gen2_model.drift_ppm() << " ppm"
                  << " inliers=" << gen2_model.inlier_count << "/" << gen2_model.samples_in_window
                  << " | test fixed p99=" << s2_fix.p99 << " ms (max=" << s2_fix.max_val << ")"
                  << " vs linear p99=" << s2_lin.p99 << " ms (max=" << s2_lin.max_val
                  << ", N=" << s2_lin.count << ")\n";
    }
    return 0;
}
