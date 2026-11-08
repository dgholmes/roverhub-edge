// Lists every DDS topic the robot is publishing, with its type name.
//
// This is a diagnostic, not part of the bridge. It answers two questions that
// nothing else we have can answer:
//
//   1. "Is the robot's controller actually publishing?" -- distinct from
//      "can we read rt/lower/state", which also fails on an XTypes type-hash
//      mismatch (docs/audit/2026-10-16-dds-type-mismatch-and-firmware-skew.md).
//      A scan that lists topics while probe_lower_state.py reads nothing is
//      the signature of a mismatch rather than a dead link.
//
//   2. "Which of the SDK's undocumented message types does this firmware
//      actually run?" The C++ headers ship SlamState_, MapState_, PatrolReq_,
//      LocationInfo_, OdomState_, AvoidObstacleState_ and more, none of which
//      appear in the SDK's own low_level.md topic tables and none of which the
//      Python binding exposes. Whether the robot publishes them is a question
//      about this firmware, answerable only by looking.
//
// It reads the DDS builtin DCPSPublication topic, so it sees publishers
// without needing their type definitions compiled in.
//
// Output is one line per discovered publication, sorted by arrival:
//
//     rt/lower/state                 dobotmh4::msg::dds_::LowerState_
//
// Exit 0 if anything was discovered, 1 if nothing was within the timeout.

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "dds/dds.h"

namespace {

constexpr int32_t kMaxSamplesPerTake = 64;

double seconds_arg(int argc, char** argv, const char* flag, double fallback) {
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::strcmp(argv[i], flag) == 0) return std::atof(argv[i + 1]);
    }
    return fallback;
}

}  // namespace

int main(int argc, char** argv) {
    const double scan_s = seconds_arg(argc, argv, "--scan-s", 8.0);

    const dds_entity_t participant = dds_create_participant(DDS_DOMAIN_DEFAULT, NULL, NULL);
    if (participant < 0) {
        std::fprintf(stderr, "dds_create_participant failed: %s\n", dds_strretcode(-participant));
        return 2;
    }

    const dds_entity_t reader =
        dds_create_reader(participant, DDS_BUILTIN_TOPIC_DCPSPUBLICATION, NULL, NULL);
    if (reader < 0) {
        std::fprintf(stderr, "dds_create_reader(DCPSPublication) failed: %s\n",
                     dds_strretcode(-reader));
        dds_delete(participant);
        return 2;
    }

    std::fprintf(stderr, "scanning for %.1fs ...\n", scan_s);

    // (topic, type) pairs -- a topic can legitimately appear under more than one
    // type while two participants disagree, and that disagreement is exactly
    // what we want visible rather than collapsed away.
    std::set<std::pair<std::string, std::string>> found;
    const dds_time_t deadline = dds_time() + static_cast<dds_duration_t>(scan_s * DDS_NSECS_IN_SEC);

    while (dds_time() < deadline) {
        void* samples[kMaxSamplesPerTake] = {0};
        dds_sample_info_t infos[kMaxSamplesPerTake];
        const dds_return_t taken =
            dds_take(reader, samples, infos, kMaxSamplesPerTake, kMaxSamplesPerTake);
        if (taken < 0) {
            std::fprintf(stderr, "dds_take failed: %s\n", dds_strretcode(-taken));
            break;
        }
        for (dds_return_t i = 0; i < taken; ++i) {
            if (!infos[i].valid_data) continue;
            const dds_builtintopic_endpoint_t* ep =
                static_cast<const dds_builtintopic_endpoint_t*>(samples[i]);
            if (ep->topic_name == NULL || ep->type_name == NULL) continue;
            found.insert({ep->topic_name, ep->type_name});
        }
        if (taken > 0) dds_return_loan(reader, samples, taken);
        dds_sleepfor(DDS_MSECS(200));
    }

    dds_delete(participant);

    if (found.empty()) {
        std::fprintf(stderr,
                     "no publications discovered -- check the wired link and CYCLONEDDS_URI\n");
        return 1;
    }

    size_t width = 0;
    for (const auto& entry : found) width = std::max(width, entry.first.size());
    for (const auto& entry : found) {
        std::printf("%-*s  %s\n", static_cast<int>(width), entry.first.c_str(),
                    entry.second.c_str());
    }
    std::fprintf(stderr, "%zu publication(s)\n", found.size());
    return 0;
}
