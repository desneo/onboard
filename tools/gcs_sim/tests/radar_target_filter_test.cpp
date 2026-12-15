#ifdef NDEBUG
#undef NDEBUG
#endif
#include "radar_target_filter.h"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace {

constexpr double kMetersPerLatitudeDegree = 111319.49079327357;

plane::common::VehicleState friendly(const std::string& id, double north_m, double vn_m_s = 0.0) {
    plane::common::VehicleState state;
    state.planeId = id;
    state.geoPos.latitude = 30.0 + north_m / kMetersPerLatitudeDegree;
    state.geoPos.longitude = 120.0;
    state.geoPos.altitude = 100.0F;
    state.vn_m_s = static_cast<float>(vn_m_s);
    return state;
}

nlohmann::json track(const std::string& id, double north_m, const std::string& state = "confirmed") {
    return {{"track_id", id},
            {"state", state},
            {"latitude", 30.0 + north_m / kMetersPerLatitudeDegree},
            {"longitude", 120.0},
            {"altitude_msl_m", 100.0},
            {"unknown_field", "ignored"}};
}

std::string scan(std::int64_t timestamp_ms, std::vector<nlohmann::json> tracks) {
    return nlohmann::json{{"type", "radar_tracks"},
                          {"schema_version", 999},
                          {"timestamp_ms", timestamp_ms},
                          {"unknown_top_level", true},
                          {"tracks", std::move(tracks)}}
        .dump();
}

bool contains_id(const std::vector<plane::common::GcsTarget>& targets, const std::string& id) {
    return std::any_of(targets.begin(), targets.end(), [&](const auto& target) { return target.trackId == id; });
}

}  // namespace

int main() {
    using plane::gcs_sim::RadarFilterConfig;
    using plane::gcs_sim::RadarTargetFilter;

    constexpr std::int64_t kTime = 1'800'000'000'000LL;
    std::vector<plane::common::GcsTarget> output;
    std::string error;

    RadarTargetFilter no_state;
    assert(!no_state.process_scan(scan(kTime, {track("unknown", 100.0)}), kTime, output, error));

    // 贪心匹配会选 F1->+4 m，导致 F2->-5 m 超出 10 m；全局最优为 F1->-5、F2->+4。
    RadarTargetFilter global(RadarFilterConfig{10.0, 3000});
    assert(global.update_friendly("uav1", friendly("uav1", 0.0), kTime, error));
    assert(global.update_friendly("uav2", friendly("uav2", 8.0), kTime, error));
    const std::string global_scan = scan(kTime, {track("self-a", 4.0), track("self-b", -5.0), track("target-a", 100.0),
                                                 track("target-b", 200.0), track("tentative", 300.0, "tentative")});
    assert(global.process_scan(global_scan, kTime, output, error));
    assert(output.size() == 2);
    assert(contains_id(output, "target-a"));
    assert(contains_id(output, "target-b"));
    assert(!contains_id(output, "self-a"));
    assert(!contains_id(output, "self-b"));
    assert(output.front().timestamp_ms == kTime);

    const std::string double_encoded = nlohmann::json(global_scan).dump();
    assert(global.process_scan(double_encoded, kTime, output, error));
    assert(output.size() == 2);

    // radar_tracks 是唯一 UDP 报文类型；空扫描和保持航迹都是合法扫描，
    // 但只有 confirmed 航迹可以生成 GcsTarget。
    assert(global.process_scan(scan(kTime, {}), kTime, output, error));
    assert(output.empty());
    assert(global.process_scan(scan(kTime, {track("coasting", 100.0, "coasting")}), kTime, output, error));
    assert(output.empty());

    RadarTargetFilter projected(RadarFilterConfig{2.0, 3000});
    assert(projected.update_friendly("uav1", friendly("uav1", 0.0, 10.0), kTime, error));
    assert(projected.process_scan(scan(kTime + 1000, {track("projected-self", 10.0), track("target", 100.0)}),
                                  kTime + 1000, output, error));
    assert(output.size() == 1 && output.front().trackId == "target");

    RadarTargetFilter stale;
    assert(stale.update_friendly("uav1", friendly("uav1", 0.0), kTime, error));
    assert(!stale.process_scan(scan(kTime + 4000, {track("self", 0.0)}), kTime + 4000, output, error));

    RadarTargetFilter unmatched(RadarFilterConfig{5.0, 3000});
    assert(unmatched.update_friendly("uav1", friendly("uav1", 0.0), kTime, error));
    assert(unmatched.process_scan(scan(kTime, {track("target-only", 100.0)}), kTime, output, error));
    assert(output.size() == 1 && output.front().trackId == "target-only");

    // 7790 只传输雷达航迹；雷达帧不需要包含 Zenoh 中的每一架友机。
    RadarTargetFilter fewer_tracks(RadarFilterConfig{5.0, 3000});
    assert(fewer_tracks.update_friendly("uav1", friendly("uav1", 0.0), kTime, error));
    assert(fewer_tracks.update_friendly("uav2", friendly("uav2", 50.0), kTime, error));
    assert(fewer_tracks.process_scan(scan(kTime, {track("target", 100.0)}), kTime, output, error));
    assert(output.size() == 1 && output.front().trackId == "target");

    RadarTargetFilter malformed;
    assert(!malformed.process_scan("{bad json", kTime, output, error));
    assert(!malformed.process_scan(
        nlohmann::json{{"type", "radar_status"}, {"timestamp_ms", kTime}, {"tracks", nlohmann::json::array()}}
            .dump(),
        kTime, output, error));
    // 布尔字段不得被当作数字解析，越界配置应被拒绝。
    assert(!malformed.process_scan(
        nlohmann::json{{"type", "radar_tracks"}, {"timestamp_ms", true}, {"tracks", nlohmann::json::array()}}.dump(),
        kTime, output, error));

    RadarTargetFilter invalid_cfg(RadarFilterConfig{-1.0, 3000});
    assert(invalid_cfg.update_friendly("uav1", friendly("uav1", 0.0), kTime, error));
    assert(!invalid_cfg.process_scan(scan(kTime, {track("t1", 100.0)}), kTime, output, error));

    // 单调时钟新鲜度校验：即使系统墙钟跳变 +1 小时，只要单调时钟未超限，友机状态仍应保持有效。
    RadarTargetFilter mono_filter(RadarFilterConfig{5.0, 3000});
    assert(mono_filter.update_friendly("uav1", friendly("uav1", 0.0), kTime, error, /*received_mono_ms=*/10000));
    assert(mono_filter.process_scan(scan(kTime, {track("self", 0.0), track("enemy", 100.0)}), kTime + 3'600'000,
                                    output, error, /*now_mono_ms=*/11000));
    assert(output.size() == 1 && output.front().trackId == "enemy");
    // 当单调时钟超过 timeout 时应判定友机过期。
    assert(!mono_filter.process_scan(scan(kTime, {track("enemy", 100.0)}), kTime, output, error,
                                     /*now_mono_ms=*/14000));

    // 友机下线移除后不再因过期锁死剩余在线友机的雷达转发。
    RadarTargetFilter offline_cleanup(RadarFilterConfig{5.0, 3000});
    assert(offline_cleanup.update_friendly("uav1", friendly("uav1", 0.0), kTime, error, /*received_mono_ms=*/1000));
    assert(offline_cleanup.update_friendly("uav2", friendly("uav2", 50.0), kTime, error, /*received_mono_ms=*/1000));
    assert(offline_cleanup.update_friendly("uav1", friendly("uav1", 0.0), kTime + 4000, error, /*received_mono_ms=*/5000));
    assert(!offline_cleanup.process_scan(scan(kTime + 4000, {track("enemy", 100.0)}), kTime + 4000, output, error,
                                         /*now_mono_ms=*/5000));
    offline_cleanup.remove_friendly("uav2");
    assert(offline_cleanup.process_scan(scan(kTime + 4000, {track("enemy", 100.0)}), kTime + 4000, output, error,
                                        /*now_mono_ms=*/5000));
    assert(output.size() == 1 && output.front().trackId == "enemy");
    return 0;
}
