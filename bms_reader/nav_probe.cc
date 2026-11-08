// Subscribes to the robot's navigation, SLAM and mapping state topics with
// their real types, and reports what arrives.
//
// Why this is C++ and not a Python script: the `dobot_algo` types are not in
// the Python binding (`dds_middleware_python` 0.25.11 exports 118 names and
// none of them is SlamState, MapState, LocRes or PoseState), and `ros2 topic
// echo` cannot deserialize them either without Dobot's ROS message packages.
// The generated C++ headers for all of them ship in the .deb we already vendor
// -- `dist/dds-middleware-with-thirdparty_0.25.11_arm64.deb` -- which is what
// makes this probe possible at all.
//
// It exists to settle one question from the autonomous-patrol design (§4a.4,
// "a dormant mapping subsystem"): does the robot's own SLAM run, and can it be
// started? `dds_topic_scan --all` answers the first half from endpoint counts
// alone. This answers the second half the only way that is conclusive --
// subscribe with the real type and see whether a single sample ever lands.
//
// READ-ONLY, deliberately. The request topics (rt/map/req, rt/loc/req,
// rt/navigation/param_req) would start or stop mapping on a live robot, and
// nothing here publishes anything.
//
//     ./nav_probe --seconds 20

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "dds_middleware.hpp"

#include "avoid_obstacle_state.hpp"
#include "can_info.hpp"
#include "connection_state.hpp"
#include "loc_res.hpp"
#include "map_res.hpp"
#include "map_state.hpp"
#include "nav_param_res.hpp"
#include "pose_state.hpp"
#include "slam_state.hpp"

namespace {

std::atomic<bool> g_stop{false};
void handle_signal(int) { g_stop.store(true); }

bool g_stream = false;
std::string g_only;          // substring filter on topic, empty = everything
double g_stream_hz = 2.0;

double wall_clock_s() {
    using namespace std::chrono;
    return duration<double>(system_clock::now().time_since_epoch()).count();
}

struct Slot {
    std::string topic;
    std::string note;
    std::atomic<long long> count{0};
    std::mutex mutex;
    std::string first;
    std::chrono::steady_clock::time_point last_streamed =
        std::chrono::steady_clock::time_point::min();
};

std::vector<std::unique_ptr<Slot>> g_slots;
std::vector<std::shared_ptr<void>> g_subscriptions;

// Keeping the subscription alive matters: create_subscription returns a
// shared_ptr and letting it fall out of scope tears the reader down again,
// which looks exactly like a silent topic.
template <typename T, typename Format>
void probe(const std::shared_ptr<dds_middleware::DDSMiddleware>& middleware,
           const std::string& topic, const std::string& note, Format format) {
    if (!g_only.empty() && topic.find(g_only) == std::string::npos) return;
    g_slots.push_back(std::make_unique<Slot>());
    Slot* slot = g_slots.back().get();
    slot->topic = topic;
    slot->note = note;
    auto subscription = middleware->create_subscription<T>(
        topic,
        [slot, format](const T& sample) {
            slot->count.fetch_add(1);
            std::lock_guard<std::mutex> guard(slot->mutex);
            if (slot->first.empty()) slot->first = format(sample);
            if (!g_stream) return;
            // Throttled inside the lock so two callback threads cannot both
            // decide they own this interval.
            const auto now = std::chrono::steady_clock::now();
            const auto gap = std::chrono::duration<double>(now - slot->last_streamed).count();
            if (slot->last_streamed != std::chrono::steady_clock::time_point::min()
                && gap < 1.0 / g_stream_hz) {
                return;
            }
            slot->last_streamed = now;
            std::printf("%.3f  %-24s %s\n", wall_clock_s(), slot->topic.c_str(),
                        format(sample).c_str());
            std::fflush(stdout);
        },
        dds_middleware::QoSProfile::SensorData());
    if (!subscription) {
        std::fprintf(stderr, "could not subscribe to %s\n", topic.c_str());
        return;
    }
    g_subscriptions.push_back(subscription);
}

}  // namespace

int main(int argc, char** argv) {
    double seconds = 20.0;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--stream") == 0) {
            g_stream = true;
        } else if (i + 1 < argc && std::strcmp(argv[i], "--seconds") == 0) {
            seconds = std::atof(argv[++i]);
        } else if (i + 1 < argc && std::strcmp(argv[i], "--only") == 0) {
            g_only = argv[++i];
        } else if (i + 1 < argc && std::strcmp(argv[i], "--stream-hz") == 0) {
            g_stream_hz = std::atof(argv[++i]);
        }
    }
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    auto middleware = std::make_shared<dds_middleware::DDSMiddleware>(0);
    using namespace dobot_algo::msg::dds_;
    using dobotmh4::msg::dds_::ConnectionState_;

    probe<SlamState_>(middleware, "rt/slam/state", "the SLAM subsystem's own state",
                      [](const SlamState_& s) {
                          std::ostringstream os;
                          os << "current_state=" << static_cast<int>(s.current_state())
                             << " map_name=\"" << s.map_name() << "\""
                             << " error=\"" << s.error_message() << "\"";
                          return os.str();
                      });

    probe<MapState_>(middleware, "rt/map/state", "the robot's own stored map list",
                     [](const MapState_& s) {
                         std::ostringstream os;
                         os << s.maps().size() << " map(s)";
                         for (const auto& item : s.maps()) {
                             os << " [" << item.map_name() << " status="
                                << static_cast<int>(item.status()) << " "
                                << static_cast<int>(item.percent()) << "%]";
                         }
                         return os.str();
                     });

    probe<MapRes_>(middleware, "rt/map/res", "replies to rt/map/req",
                   [](const MapRes_& s) {
                       std::ostringstream os;
                       os << "success=" << (s.success() ? "true" : "false")
                          << " error=\"" << s.error_message() << "\""
                          << " maps=" << s.maps().size();
                       return os.str();
                   });

    probe<LocRes_>(middleware, "rt/loc/res", "replies to rt/loc/req (relocalization)",
                   [](const LocRes_& s) {
                       std::ostringstream os;
                       os << "success=" << (s.success() ? "true" : "false")
                          << " error=\"" << s.error_message() << "\"";
                       return os.str();
                   });

    probe<NavParamRes_>(middleware, "rt/navigation/param_res", "replies to nav param requests",
                        [](const NavParamRes_& s) {
                            std::ostringstream os;
                            os << "success=" << (s.success() ? "true" : "false")
                               << " error=\"" << s.error_message() << "\"";
                            return os.str();
                        });

    probe<PoseState_>(middleware, "rt/pose/state", "pose relative to a stored map",
                      [](const PoseState_& s) {
                          std::ostringstream os;
                          os << std::fixed << std::setprecision(3)
                             << "current_state=" << static_cast<int>(s.current_state())
                             << " map_name=\"" << s.map_name() << "\""
                             << " type=\"" << s.type() << "\""
                             << " yaw=" << s.yaw();
                          return os.str();
                      });

    // The control: this one HAS a publisher, so a run where everything reads
    // zero including this one means the probe is broken, not the robot silent.
    probe<AvoidObstacleState_>(middleware, "rt/avoid_obstacle/state",
                               "CONTROL -- known publisher",
                               [](const AvoidObstacleState_& s) {
                                   std::ostringstream os;
                                   os << "current_state=" << static_cast<int>(s.current_state())
                                      << " is_obstacle_detected="
                                      << static_cast<int>(s.is_obstacle_detected());
                                   return os.str();
                               });

    // Charging: the SDK has no charge flag, no battery current and no "plugged
    // in" anywhere (grepped every header). CanErrdata_ carries vbus and vin,
    // the only voltages the robot reports at all, so they were the obvious
    // candidate.
    //
    // They do not work, tested 2026-11-08 across an unplug and a re-plug: with
    // the charger OUT for 420 s vbus held a constant 535 with zero variation,
    // and vin jittered over the same set as when plugged. Internal rails, not
    // charger input. Kept here anyway -- it is live pack-side telemetry nothing
    // else reports, and the next person to have this idea should find the
    // measurement rather than repeat it.
    probe<dobotmh4::msg::dds_::CanInfo_>(
        middleware, "rt/can/info", "CHARGING CANDIDATE -- vbus / vin",
        [](const dobotmh4::msg::dds_::CanInfo_& s) {
            std::ostringstream os;
            const auto& e = s.can_errdata();
            os << "vbus=" << static_cast<unsigned>(e.vbus())
               << " vin=" << static_cast<unsigned>(e.vin())
               << " hw=" << static_cast<unsigned>(e.hw())
               << " sys=" << static_cast<unsigned>(e.sys());
            return os.str();
        });

    probe<ConnectionState_>(middleware, "rt/connection/state", "CONTROL -- known publisher",
                            [](const ConnectionState_& s) {
                                std::ostringstream os;
                                os << "connection_type="
                                   << static_cast<int>(s.connection_type());
                                return os.str();
                            });

    std::fprintf(stderr, "listening on %zu topic(s) for %.0fs ...\n", g_slots.size(), seconds);
    const auto deadline = std::chrono::steady_clock::now()
                          + std::chrono::milliseconds(static_cast<long long>(seconds * 1000));
    while (!g_stop.load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    size_t width = 0;
    for (const auto& slot : g_slots) width = std::max(width, slot->topic.size());
    std::printf("\n%-*s  %8s  %s\n", static_cast<int>(width), "TOPIC", "SAMPLES", "NOTE");
    for (const auto& slot : g_slots) {
        std::printf("%-*s  %8lld  %s\n", static_cast<int>(width), slot->topic.c_str(),
                    slot->count.load(), slot->note.c_str());
    }
    std::printf("\nFirst sample of each topic that produced one:\n");
    bool any = false;
    for (const auto& slot : g_slots) {
        std::lock_guard<std::mutex> guard(slot->mutex);
        if (slot->first.empty()) continue;
        any = true;
        std::printf("  %s\n    %s\n", slot->topic.c_str(), slot->first.c_str());
    }
    if (!any) std::printf("  (none)\n");
    return 0;
}
