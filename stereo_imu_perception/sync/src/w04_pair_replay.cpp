#include "frame_pairer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> out;
    std::string cur;
    for (size_t i = 0; i < line.size(); ++i) {
        char c = line[i];
        if (c == '\r') continue;
        if (c == ',') {
            out.push_back(cur);
            cur.clear();
        } else {
            cur.push_back(c);
        }
    }
    out.push_back(cur);
    return out;
}

int find_col(const std::vector<std::string>& hdr, const std::string& name) {
    for (size_t i = 0; i < hdr.size(); ++i) {
        if (hdr[i] == name) return static_cast<int>(i);
    }
    return -1;
}

double percentile_plan(std::vector<double> vals, double q) {
    if (vals.empty()) return 0.0;
    std::sort(vals.begin(), vals.end());
    size_t idx = static_cast<size_t>(std::ceil(q * static_cast<double>(vals.size())));
    if (idx > 0) --idx;
    if (idx >= vals.size()) idx = vals.size() - 1;
    return vals[idx];
}

uint64_t count_seq_gaps(const std::vector<sip::SyncFrame>& frames, sip::Side side) {
    bool have = false;
    uint32_t prev_gen = 0, prev_seq = 0;
    uint64_t miss = 0;
    for (size_t i = 0; i < frames.size(); ++i) {
        const sip::SyncFrame& f = frames[i];
        if (f.side != side) continue;
        if (have && f.generation == prev_gen && f.sequence > prev_seq + 1) {
            miss += static_cast<uint64_t>(f.sequence - prev_seq - 1);
        }
        have = true;
        prev_gen = f.generation;
        prev_seq = f.sequence;
    }
    return miss;
}

std::vector<double> parse_windows(const std::string& s) {
    std::vector<double> out;
    std::istringstream iss(s);
    std::string tok;
    while (std::getline(iss, tok, ',')) {
        if (!tok.empty()) out.push_back(std::stod(tok));
    }
    return out;
}

void print_usage(const char* prog) {
    std::cerr
        << "Usage: " << prog << " --input-csv <frames.csv> --summary-json <out.json>\n"
        << "  [--windows-ms 1,5,15] [--max-wait-ms 60] [--reorder-hold-ms 10]\n"
        << "  [--clone-from-source cam0] [--max-frames 2000]\n"
        << "  [--offset-right-ms 0] [--drop-every-right 0]\n"
        << "  [--dup-every-left 0] [--reorder-every-right 0]\n"
        << "  [--inject-restart-at 0]\n"
        << "  [--pairs-csv <out.csv>]\n";
}

} // namespace

int main(int argc, char* argv[]) {
    std::string input_csv, summary_json, pairs_csv, clone_src;
    std::string windows_str = "1,5,15";
    double max_wait_ms = 60.0;
    double reorder_hold_ms = 10.0;
    double offset_right_ms = 0.0;
    uint32_t max_frames = 0;
    uint32_t drop_every_right = 0;
    uint32_t dup_every_left = 0;
    uint32_t reorder_every_right = 0;
    uint32_t inject_restart_at = 0;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](const char* flag) -> const char* {
            if (i + 1 >= argc) { std::cerr << "Missing value for " << flag << "\n"; return NULL; }
            return argv[++i];
        };
        if (a == "--input-csv") { const char* v = need("--input-csv"); if (!v) return 2; input_csv = v; }
        else if (a == "--summary-json") { const char* v = need("--summary-json"); if (!v) return 2; summary_json = v; }
        else if (a == "--pairs-csv") { const char* v = need("--pairs-csv"); if (!v) return 2; pairs_csv = v; }
        else if (a == "--clone-from-source") { const char* v = need("--clone-from-source"); if (!v) return 2; clone_src = v; }
        else if (a == "--windows-ms") { const char* v = need("--windows-ms"); if (!v) return 2; windows_str = v; }
        else if (a == "--max-wait-ms") { const char* v = need("--max-wait-ms"); if (!v) return 2; max_wait_ms = std::stod(v); }
        else if (a == "--reorder-hold-ms") { const char* v = need("--reorder-hold-ms"); if (!v) return 2; reorder_hold_ms = std::stod(v); }
        else if (a == "--offset-right-ms") { const char* v = need("--offset-right-ms"); if (!v) return 2; offset_right_ms = std::stod(v); }
        else if (a == "--max-frames") { const char* v = need("--max-frames"); if (!v) return 2; max_frames = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--drop-every-right") { const char* v = need("--drop-every-right"); if (!v) return 2; drop_every_right = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--dup-every-left") { const char* v = need("--dup-every-left"); if (!v) return 2; dup_every_left = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--reorder-every-right") { const char* v = need("--reorder-every-right"); if (!v) return 2; reorder_every_right = static_cast<uint32_t>(std::stoul(v)); }
        else if (a == "--inject-restart-at") { const char* v = need("--inject-restart-at"); if (!v) return 2; inject_restart_at = static_cast<uint32_t>(std::stoul(v)); }
        else { print_usage(argv[0]); return 2; }
    }

    if (input_csv.empty() || summary_json.empty()) {
        print_usage(argv[0]);
        return 2;
    }

    std::ifstream ifs(input_csv.c_str());
    if (!ifs.is_open()) {
        std::cerr << "[ERROR] Cannot open " << input_csv << "\n";
        return 1;
    }

    std::string header_line;
    if (!std::getline(ifs, header_line)) {
        std::cerr << "[ERROR] Empty CSV: " << input_csv << "\n";
        return 1;
    }
    std::vector<std::string> hdr = split_csv(header_line);
    int c_src = find_col(hdr, "source");
    int c_gen = find_col(hdr, "generation");
    int c_seq = find_col(hdr, "sequence");
    int c_clk = find_col(hdr, "clock_id");
    int c_dq = find_col(hdr, "dq_ns");
    int c_trig = find_col(hdr, "trigger_id");
    if (c_src < 0 || c_gen < 0 || c_seq < 0 || c_clk < 0 || c_dq < 0) {
        std::cerr << "[ERROR] Missing required columns in " << input_csv << "\n";
        return 1;
    }

    std::vector<sip::SyncFrame> stream;
    std::string line;
    uint32_t src_count = 0;
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        std::vector<std::string> cols = split_csv(line);
        if (static_cast<int>(cols.size()) <= std::max(std::max(c_src, c_dq), std::max(c_gen, c_seq))) continue;
        std::string src = cols[static_cast<size_t>(c_src)];
        uint32_t gen = static_cast<uint32_t>(std::stoul(cols[static_cast<size_t>(c_gen)]));
        uint32_t seq = static_cast<uint32_t>(std::stoul(cols[static_cast<size_t>(c_seq)]));
        uint64_t dq_ns = static_cast<uint64_t>(std::stoull(cols[static_cast<size_t>(c_dq)]));
        std::string clk = cols[static_cast<size_t>(c_clk)];
        int64_t trig = -1;
        if (c_trig >= 0 && !cols[static_cast<size_t>(c_trig)].empty()) {
            trig = static_cast<int64_t>(std::stoll(cols[static_cast<size_t>(c_trig)]));
        }

        if (!clone_src.empty()) {
            if (src != clone_src) continue;
            if (max_frames > 0 && src_count >= max_frames) break;
            uint32_t out_gen = (inject_restart_at > 0 && src_count >= inject_restart_at) ? (gen + 1U) : gen;
            uint32_t out_seq = (inject_restart_at > 0 && src_count >= inject_restart_at)
                                   ? (src_count - inject_restart_at)
                                   : src_count;

            sip::SyncFrame lf;
            lf.side = sip::Side::LEFT;
            lf.generation = out_gen;
            lf.sequence = out_seq;
            lf.trigger_id = -1;
            lf.stamp_ns = dq_ns;
            lf.arrive_ns = dq_ns;
            lf.clock_id = clk;
            stream.push_back(lf);

            if (dup_every_left > 0 && src_count > 0 && (src_count % dup_every_left == 0)) {
                stream.push_back(lf);
            }

            if (!(drop_every_right > 0 && src_count > 0 && (src_count % drop_every_right == 0))) {
                sip::SyncFrame rf = lf;
                rf.side = sip::Side::RIGHT;
                int64_t off_ns = static_cast<int64_t>(offset_right_ms * 1e6);
                rf.stamp_ns = static_cast<uint64_t>(static_cast<int64_t>(dq_ns) + off_ns);
                rf.arrive_ns = rf.stamp_ns;
                stream.push_back(rf);
            }
            ++src_count;
        } else {
            if (src != "left" && src != "right") continue;
            sip::SyncFrame f;
            f.side = (src == "left") ? sip::Side::LEFT : sip::Side::RIGHT;
            f.generation = gen;
            f.sequence = seq;
            f.trigger_id = trig;
            f.stamp_ns = dq_ns;
            f.arrive_ns = dq_ns;
            f.clock_id = clk;
            stream.push_back(f);
        }
    }

    if (stream.empty()) {
        std::cerr << "[ERROR] No matching frames loaded from " << input_csv << "\n";
        return 1;
    }

    if (clone_src.empty()) {
        std::stable_sort(stream.begin(), stream.end(), [](const sip::SyncFrame& a, const sip::SyncFrame& b) {
            return a.arrive_ns < b.arrive_ns;
        });
    } else if (reorder_every_right > 0) {
        // Swap adjacent right frames periodically to test out-of-order handling.
        uint32_t rc = 0;
        for (size_t i = 0; i + 2 < stream.size(); ++i) {
            if (stream[i].side == sip::Side::RIGHT && stream[i].generation == stream[i + 2].generation) {
                ++rc;
                if (rc % reorder_every_right == 0 && stream[i + 2].side == sip::Side::RIGHT) {
                    std::swap(stream[i], stream[i + 2]);
                    stream[i].arrive_ns = stream[i + 2].arrive_ns;
                }
            }
        }
    }

    uint64_t left_gaps = count_seq_gaps(stream, sip::Side::LEFT);
    uint64_t right_gaps = count_seq_gaps(stream, sip::Side::RIGHT);
    std::vector<double> windows = parse_windows(windows_str);

    std::ostringstream js;
    js << "{\n"
       << "  \"input_csv\": \"" << input_csv << "\",\n"
       << "  \"mode\": \"" << (clone_src.empty() ? "dual_csv" : "cloned_simulation") << "\",\n"
       << "  \"offset_right_ms\": " << std::fixed << std::setprecision(2) << offset_right_ms << ",\n"
       << "  \"drop_every_right\": " << drop_every_right << ",\n"
       << "  \"dup_every_left\": " << dup_every_left << ",\n"
       << "  \"reorder_every_right\": " << reorder_every_right << ",\n"
       << "  \"inject_restart_at\": " << inject_restart_at << ",\n"
       << "  \"max_wait_ms\": " << max_wait_ms << ",\n"
       << "  \"reorder_hold_ms\": " << reorder_hold_ms << ",\n"
       << "  \"left_seq_gap\": " << left_gaps << ",\n"
       << "  \"right_seq_gap\": " << right_gaps << ",\n"
       << "  \"windows\": [\n";

    for (size_t wi = 0; wi < windows.size(); ++wi) {
        sip::PairerConfig cfg;
        cfg.max_window_ns = static_cast<uint64_t>(windows[wi] * 1e6);
        cfg.max_wait_ns = static_cast<uint64_t>(max_wait_ms * 1e6);
        cfg.reorder_hold_ns = static_cast<uint64_t>(reorder_hold_ms * 1e6);
        sip::FramePairer pairer(cfg);

        std::vector<sip::PairedResult> pairs;
        std::vector<sip::DroppedSyncEvent> drops;
        for (size_t i = 0; i < stream.size(); ++i) {
            pairer.push(stream[i], pairs, drops);
        }
        pairer.flush(pairs, drops);

        const sip::PairerStats& st = pairer.stats();
        std::vector<double> abs_ms;
        abs_ms.reserve(pairs.size());
        double sum_ms = 0.0;
        for (size_t i = 0; i < pairs.size(); ++i) {
            double v = std::fabs(static_cast<double>(pairs[i].delta_ns)) / 1e6;
            abs_ms.push_back(v);
            sum_ms += v;
        }
        double mean_ms = abs_ms.empty() ? 0.0 : (sum_ms / static_cast<double>(abs_ms.size()));

        if (!pairs_csv.empty() && wi + 1 == windows.size()) {
            std::ofstream pfs(pairs_csv.c_str());
            if (pfs.is_open()) {
                pfs << "pair_id,gen,left_seq,right_seq,left_ns,right_ns,delta_ms,by_trigger_id\n";
                for (size_t i = 0; i < pairs.size(); ++i) {
                    const sip::PairedResult& p = pairs[i];
                    pfs << p.pair_id << "," << p.left.generation << ","
                        << p.left.sequence << "," << p.right.sequence << ","
                        << p.left.stamp_ns << "," << p.right.stamp_ns << ","
                        << std::fixed << std::setprecision(4)
                        << (static_cast<double>(p.delta_ns) / 1e6) << ","
                        << (p.by_trigger_id ? 1 : 0) << "\n";
                }
            }
        }

        if (wi > 0) js << ",\n";
        js << "    {\n"
           << "      \"window_ms\": " << std::setprecision(2) << windows[wi] << ",\n"
           << "      \"left_received\": " << st.left_received << ",\n"
           << "      \"right_received\": " << st.right_received << ",\n"
           << "      \"valid_pairs\": " << st.valid_pairs << ",\n"
           << "      \"pair_rate\": " << std::setprecision(5) << st.pair_rate() << ",\n"
           << "      \"generation_resets\": " << st.generation_resets << ",\n"
           << "      \"dropped_wrong_clock\": " << st.dropped_wrong_clock << ",\n"
           << "      \"dropped_duplicate\": " << st.dropped_duplicate << ",\n"
           << "      \"dropped_window_exceeded\": " << st.dropped_window_exceeded << ",\n"
           << "      \"dropped_wait_timeout\": " << st.dropped_wait_timeout << ",\n"
           << "      \"dropped_gen_flush\": " << st.dropped_gen_flush << ",\n"
           << "      \"dropped_queue_overflow\": " << st.dropped_queue_overflow << ",\n"
           << "      \"abs_delta_n\": " << abs_ms.size() << ",\n"
           << "      \"abs_delta_mean_ms\": " << std::setprecision(4) << mean_ms << ",\n"
           << "      \"abs_delta_p50_ms\": " << percentile_plan(abs_ms, 0.50) << ",\n"
           << "      \"abs_delta_p95_ms\": " << percentile_plan(abs_ms, 0.95) << ",\n"
           << "      \"abs_delta_p99_ms\": " << percentile_plan(abs_ms, 0.99) << ",\n"
           << "      \"abs_delta_max_ms\": " << (abs_ms.empty() ? 0.0 : *std::max_element(abs_ms.begin(), abs_ms.end())) << "\n"
           << "    }";
        std::cout << "[win=" << windows[wi] << "ms] L=" << st.left_received
                  << " R=" << st.right_received << " pairs=" << st.valid_pairs
                  << " rate=" << std::fixed << std::setprecision(4) << st.pair_rate()
                  << " win_drop=" << st.dropped_window_exceeded
                  << " timeout=" << st.dropped_wait_timeout
                  << " dup=" << st.dropped_duplicate
                  << " gen_flush=" << st.dropped_gen_flush
                  << " p99=" << std::setprecision(3) << percentile_plan(abs_ms, 0.99) << "ms\n";
    }
    js << "\n  ]\n}\n";

    std::ofstream ofs(summary_json.c_str());
    if (!ofs.is_open()) {
        std::cerr << "[ERROR] Cannot write " << summary_json << "\n";
        return 1;
    }
    ofs << js.str();
    return 0;
}
