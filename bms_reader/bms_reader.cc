// Reads the robot's BMS state over DDS and prints it as JSON lines on stdout.
//
// Why this exists in C++ when the rest of the bridge is Python: the shipped
// Python binding (dds_middleware_python 0.25.11) exposes exactly ONE field of
// BmsState -- battery_level. The C++ message definition carries three:
//
//     uint16_t bat_id        battery pack identity
//     uint16_t battery_level percent, the one Python can already see
//     uint16_t shut_down     BMS shutdown request/flag
//
// bat_id and shut_down are unreachable from Python at this SDK version, so a
// small C++ subscriber is the only way to read them. Verified against the
// headers shipped in dist/dds-middleware-with-thirdparty_0.25.11_arm64.deb
// (include/bms_state.hpp).
//
// What this does NOT give you, despite what the vendored example suggests:
// the vendored low_level/cpp/e6_bms_state_sub.cc calls bms.bms_work_time()
// and bms.battery_now_current(). Neither method exists on BmsState_ at this
// version -- that example does not compile against its own SDK. Battery
// current is absent from the message definition entirely, not merely from the
// Python binding, so there is no C++ route to it either. See
// docs/09-ros2-slam-nav2-plan.md Q17.
//
// Output is one JSON object per line, flushed per line so a parent process
// reading the pipe sees each sample as it lands:
//
//     {"t":1762596000.421,"seq":17,"battery_level":78,"bat_id":3,"shut_down":0}
//
// stdout carries nothing but those lines; every diagnostic goes to stderr.

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "dds_middleware.hpp"
#include "lower_state.hpp"

using namespace dobotmh4::msg::dds_;

namespace {

std::atomic<bool> g_stop{false};
std::atomic<long long> g_samples{0};

void handle_signal(int) { g_stop.store(true); }

double wall_clock_s() {
    using namespace std::chrono;
    return duration<double>(system_clock::now().time_since_epoch()).count();
}

struct Options {
    double hz = 2.0;
    bool once = false;
    double first_sample_timeout_s = 10.0;
    std::string topic = "rt/lower/state";
};

void usage(const char* argv0) {
    std::cerr
        << "usage: " << argv0 << " [--hz N] [--once] [--timeout-s N] [--topic NAME]\n"
        << "\n"
        << "  --hz N         max JSON lines per second (default 2)\n"
        << "  --once         print one sample and exit\n"
        << "  --timeout-s N  exit 1 if no sample arrives within N seconds (default 10);\n"
        << "                 applies to the FIRST sample only -- a later stall is left\n"
        << "                 for the parent to judge from the 't' field\n"
        << "  --topic NAME   DDS topic (default rt/lower/state)\n";
}

// Returns false if the arguments are unusable; prints the reason itself.
bool parse_args(int argc, char** argv, Options& opts) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next = [&](const char* what) -> const char* {
            if (i + 1 >= argc) {
                std::cerr << arg << " needs a " << what << "\n";
                return nullptr;
            }
            return argv[++i];
        };
        if (arg == "--once") {
            opts.once = true;
        } else if (arg == "--hz") {
            const char* v = next("value");
            if (!v) return false;
            opts.hz = std::atof(v);
            if (opts.hz <= 0.0) {
                std::cerr << "--hz must be greater than 0\n";
                return false;
            }
        } else if (arg == "--timeout-s") {
            const char* v = next("value");
            if (!v) return false;
            opts.first_sample_timeout_s = std::atof(v);
        } else if (arg == "--topic") {
            const char* v = next("name");
            if (!v) return false;
            opts.topic = v;
        } else if (arg == "-h" || arg == "--help") {
            usage(argv[0]);
            std::exit(0);
        } else {
            std::cerr << "unknown argument: " << arg << "\n";
            usage(argv[0]);
            return false;
        }
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    Options opts;
    if (!parse_args(argc, argv, opts)) return 2;

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    std::mutex out_mutex;
    auto last_emit = std::chrono::steady_clock::time_point::min();
    const auto min_interval = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / opts.hz));

    auto on_lower_state = [&](const LowerState_& state) {
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> guard(out_mutex);
        // Throttle inside the lock so two callback threads cannot both decide
        // they are the one allowed to print this interval.
        if (last_emit != std::chrono::steady_clock::time_point::min() &&
            now - last_emit < min_interval) {
            return;
        }
        last_emit = now;
        const long long seq = g_samples.fetch_add(1) + 1;
        const BmsState_& bms = state.bms_state();
        // uint16_t throughout, so unsigned decimal is lossless.
        std::printf(
            "{\"t\":%.3f,\"seq\":%lld,\"battery_level\":%u,\"bat_id\":%u,\"shut_down\":%u}\n",
            wall_clock_s(), seq, static_cast<unsigned>(bms.battery_level()),
            static_cast<unsigned>(bms.bat_id()), static_cast<unsigned>(bms.shut_down()));
        std::fflush(stdout);
        if (opts.once) g_stop.store(true);
    };

    std::cerr << "subscribing to " << opts.topic << " (domain 0)\n";
    auto middleware = std::make_shared<dds_middleware::DDSMiddleware>(0);
    auto subscription = middleware->create_subscription<LowerState_>(
        opts.topic, on_lower_state, dds_middleware::QoSProfile::SensorData());
    if (!subscription) {
        std::cerr << "could not create a subscription on " << opts.topic << "\n";
        return 1;
    }

    const auto started = std::chrono::steady_clock::now();
    while (!g_stop.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        if (g_samples.load() == 0 && opts.first_sample_timeout_s > 0) {
            const double waited =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
            if (waited >= opts.first_sample_timeout_s) {
                std::cerr << "no sample on " << opts.topic << " within "
                          << opts.first_sample_timeout_s << "s -- check the wired link, "
                          << "CYCLONEDDS_URI, and whether the robot's controller is running\n";
                return 1;
            }
        }
    }

    std::cerr << "stopped after " << g_samples.load() << " emitted sample(s)\n";
    return 0;
}
