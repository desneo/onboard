#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <limits>
#include <string>

#include "communication/serialization.h"

int main() {
    plane::common::VehicleState source;
    assert(!source.inair);
    source.planeId = "uav1";
    source.inair = true;
    source.geoPos.latitude = std::numeric_limits<double>::quiet_NaN();
    source.geoPos.longitude = std::numeric_limits<double>::infinity();
    source.geoPos.height = std::numeric_limits<float>::quiet_NaN();
    source.roll_deg = std::numeric_limits<float>::quiet_NaN();
    source.airspeed_m_s = std::numeric_limits<float>::infinity();

    std::string payload;
    std::string error;
    assert(plane::communication::to_payload(source, payload, error));
    assert(payload.find("null") == std::string::npos);
    assert(payload.find("\"inair\":true") != std::string::npos);
    assert(payload.find("cameraAngle_") == std::string::npos);

    plane::common::VehicleState decoded;
    assert(plane::communication::from_payload(payload, decoded, error));
    assert(decoded.planeId == "uav1");
    assert(decoded.inair);
    assert(decoded.geoPos.latitude == 0.0);
    assert(decoded.geoPos.longitude == 0.0);
    assert(decoded.geoPos.height == 0.0F);
    assert(decoded.roll_deg == 0.0F);
    assert(decoded.airspeed_m_s == 0.0F);

    source.inair = false;
    assert(plane::communication::to_payload(source, payload, error));
    assert(payload.find("\"inair\":false") != std::string::npos);
    assert(plane::communication::from_payload(payload, decoded, error));
    assert(!decoded.inair);

    const std::string legacy_null_payload = R"({
        "planeId":"uav2",
        "geoPos":{"latitude":null,"longitude":null,"height":null,"altitude":null},
        "startPos":{"latitude":null,"longitude":null,"height":null,"altitude":null},
        "roll_deg":null,"pitch_deg":null,"yaw_deg":null,
        "vn_m_s":null,"ve_m_s":null,"vd_m_s":null,
        "airspeed_m_s":null,"voltage_v":null
    })";
    decoded.inair = true;
    assert(plane::communication::from_payload(legacy_null_payload, decoded, error));
    assert(decoded.planeId == "uav2");
    assert(!decoded.inair);
    assert(decoded.geoPos.latitude == 0.0);
    assert(decoded.roll_deg == 0.0F);
    assert(decoded.voltage_v == 0.0F);

    constexpr const char* invalid_inair_values[] = {"1", "\"true\"", "null", "[]", "{}"};
    for (const char* invalid_inair : invalid_inair_values) {
        const std::string invalid_payload =
            std::string(R"({"planeId":"uav3","geoPos":{},"inair":)") + invalid_inair + "}";
        error.clear();
        assert(!plane::communication::from_payload(invalid_payload, decoded, error));
        assert(!error.empty());
    }

    const std::string target_payload = R"({
        "trackId":"target-7","geoPos":{"latitude":30.1,"longitude":120.2,"altitude":321},
        "timestamp_ms":1800000000123
    })";
    plane::common::GcsTarget decoded_target;
    assert(plane::communication::from_payload(target_payload, decoded_target, error));
    assert(decoded_target.trackId == "target-7");
    assert(decoded_target.timestamp_ms == 1'800'000'000'123LL);
    assert(decoded_target.geoPos.latitude == 30.1);
    assert(decoded_target.geoPos.longitude == 120.2);
    assert(decoded_target.geoPos.altitude == 321.0F);

    const std::string extended_target = R"({
        "trackId":"extended","geoPos":{"latitude":30,"longitude":120,"altitude":100},
        "timestamp_ms":1800000000124,"radial_speed_m_s":-12.5,"azimuth_deg":47
    })";
    assert(plane::communication::from_payload(extended_target, decoded_target, error));
    assert(decoded_target.trackId == "extended");
    assert(decoded_target.timestamp_ms == 1'800'000'000'124LL);

    const std::string no_timestamp = R"({"trackId":"old","geoPos":{"latitude":30,"longitude":120,"altitude":100}})";
    assert(!plane::communication::from_payload(no_timestamp, decoded_target, error));

    const std::string null_latitude =
        R"({"trackId":"bad-lat","geoPos":{"latitude":null,"longitude":120,"altitude":100},"timestamp_ms":1000})";
    assert(!plane::communication::from_payload(null_latitude, decoded_target, error));
    const std::string missing_altitude =
        R"({"trackId":"bad-alt","geoPos":{"latitude":30,"longitude":120},"timestamp_ms":1000})";
    assert(!plane::communication::from_payload(missing_altitude, decoded_target, error));

    plane::common::GcsTarget encoded_target{
        "target-roundtrip", {32.123456, 119.654321, 15.5F, 88.0F}, 1'800'000'001'000LL};
    assert(plane::communication::to_payload(encoded_target, payload, error));
    assert(plane::communication::from_payload(payload, decoded_target, error));
    assert(decoded_target.trackId == encoded_target.trackId);
    assert(decoded_target.timestamp_ms == encoded_target.timestamp_ms);
    assert(decoded_target.geoPos.latitude == encoded_target.geoPos.latitude);
    assert(decoded_target.geoPos.longitude == encoded_target.geoPos.longitude);
    assert(decoded_target.geoPos.height == encoded_target.geoPos.height);
    assert(decoded_target.geoPos.altitude == encoded_target.geoPos.altitude);

    plane::common::TaskInfo decoded_task;
    const std::string legacy_task_payload =
        R"({"taskId":"t-legacy","taskCode":"AntiUav","targetTrackId":"track-1","taskAction":"Start"})";
    assert(plane::communication::from_payload(legacy_task_payload, decoded_task, error));
    assert(decoded_task.taskId == "t-legacy" && decoded_task.targetTrackId == "track-1" &&
           decoded_task.taskAction == plane::common::TaskAction::Start && decoded_task.targetHistory.empty());

    plane::common::TaskInfo task_with_history;
    task_with_history.taskId = "t-history";
    task_with_history.taskCode = plane::common::TaskCode::AntiUav;
    task_with_history.targetTrackId = "track-20";
    task_with_history.taskAction = plane::common::TaskAction::Start;
    for (std::size_t i = 0; i < plane::common::kTaskTargetHistoryMaxFrames; ++i) {
        task_with_history.targetHistory.push_back(plane::common::GcsTarget{
            "track-20",
            {32.0 + static_cast<double>(i) * 0.0001, 119.0, 20.0F, 100.0F + static_cast<float>(i)},
            1'800'000'000'000LL + static_cast<std::int64_t>(i) * 500LL});
    }
    assert(plane::communication::to_payload(task_with_history, payload, error));
    assert(plane::communication::from_payload(payload, decoded_task, error));
    assert(decoded_task.taskId == "t-history" &&
           decoded_task.targetHistory.size() == plane::common::kTaskTargetHistoryMaxFrames &&
           decoded_task.targetHistory.front().timestamp_ms == 1'800'000'000'000LL &&
           decoded_task.targetHistory.back().timestamp_ms == 1'800'000'009'500LL);

    // TaskAction::Stop 若携带合法 targetHistory 数组仍允许解码，避免中止指令被拒收。
    task_with_history.taskAction = plane::common::TaskAction::Stop;
    assert(plane::communication::to_payload(task_with_history, payload, error));
    assert(plane::communication::from_payload(payload, decoded_task, error));
    assert(decoded_task.taskAction == plane::common::TaskAction::Stop &&
           decoded_task.targetHistory.size() == plane::common::kTaskTargetHistoryMaxFrames);

    // 超过 20 帧或类型/元素非法时拒绝编解码。
    task_with_history.targetHistory.push_back(task_with_history.targetHistory.back());
    assert(!plane::communication::to_payload(task_with_history, payload, error));
    const std::string non_array_history =
        R"({"taskId":"t-bad","taskCode":"AntiUav","targetTrackId":"track-1","taskAction":"Start","targetHistory":{}})";
    assert(!plane::communication::from_payload(non_array_history, decoded_task, error));
    const std::string invalid_item_history =
        R"({"taskId":"t-bad","taskCode":"AntiUav","targetTrackId":"track-1","taskAction":"Start","targetHistory":[{"trackId":"","geoPos":{"latitude":30,"longitude":120,"altitude":50},"timestamp_ms":1000}]})";
    assert(!plane::communication::from_payload(invalid_item_history, decoded_task, error));
    std::string over_limit_history =
        R"({"taskId":"t-over","taskCode":"AntiUav","targetTrackId":"track-1","taskAction":"Start","targetHistory":[)";
    for (std::size_t i = 0; i <= plane::common::kTaskTargetHistoryMaxFrames; ++i) {
        if (i > 0) over_limit_history += ",";
        over_limit_history +=
            R"({"trackId":"track-1","geoPos":{"latitude":30,"longitude":120,"altitude":50},"timestamp_ms":)" +
            std::to_string(1000 + i) + "}";
    }
    over_limit_history += "]}";
    assert(!plane::communication::from_payload(over_limit_history, decoded_task, error));

    for (const auto seeker_type : {plane::common::SeekerType::Unknown, plane::common::SeekerType::Strapdown,
                                   plane::common::SeekerType::TwoAxisGimbal}) {
        plane::common::PodState pod_source;
        pod_source.planeId = "uav1";
        pod_source.model = seeker_type == plane::common::SeekerType::Strapdown ? "jielian_a2416a" : "aisheng-d75";
        pod_source.seekerType = seeker_type;
        pod_source.connected = true;
        pod_source.timestamp_ms = 1234567;
        pod_source.fields.emplace("跟踪有效", true);
        assert(plane::communication::to_payload(pod_source, payload, error));
        assert(payload.find("\"canMove\"") == std::string::npos);
        assert(payload.find("\"seekerType\"") != std::string::npos);

        plane::common::PodState pod_decoded;
        assert(plane::communication::from_payload(payload, pod_decoded, error));
        assert(pod_decoded.planeId == pod_source.planeId);
        assert(pod_decoded.model == pod_source.model);
        assert(pod_decoded.seekerType == seeker_type);
        assert(pod_decoded.connected == pod_source.connected);
        assert(pod_decoded.timestamp_ms == pod_source.timestamp_ms);
        assert(pod_decoded.fields == pod_source.fields);
    }

    plane::common::PodState bad_pod;
    const std::string missing_seeker_type =
        R"({"planeId":"uav1","model":"aisheng-d75","connected":true,"timestamp_ms":1,"fields":{}})";
    assert(!plane::communication::from_payload(missing_seeker_type, bad_pod, error));
    const std::string invalid_seeker_type =
        R"({"planeId":"uav1","model":"aisheng-d75","seekerType":"InvalidSeeker","connected":true,"timestamp_ms":1,"fields":{}})";
    assert(!plane::communication::from_payload(invalid_seeker_type, bad_pod, error));

    // SystemParam 严格校验：缺失/非有限/非正数均拒绝，且失败时不破坏输出。
    plane::common::SystemParam param{15.0};
    assert(plane::communication::from_payload(R"({"safeHeight_m":25.5})", param, error));
    assert(std::fabs(param.safeHeight_m - 25.5) < 1e-6);
    for (const char* bad_param : {R"({})", R"({"safeHeight_m":0})", R"({"safeHeight_m":-5})",
                                  R"({"safeHeight_m":true})", R"({"safeHeight_m":null})", R"({"safeHeight_m":"10"})"}) {
        assert(!plane::communication::from_payload(bad_param, param, error));
        assert(std::fabs(param.safeHeight_m - 25.5) < 1e-6);
    }

    // Command 严格校验：waypoints 非数组、缺经纬度、越界或非有限坐标/起飞高度均拒绝。
    plane::common::Command cmd;
    assert(!plane::communication::from_payload(R"({"commandId":"c1","type":"Takeoff","takeoffHeight_m":true})", cmd,
                                               error));
    assert(!plane::communication::from_payload(R"({"commandId":"c2","type":"Waypoint","waypoints":{}})", cmd, error));
    assert(!plane::communication::from_payload(
        R"({"commandId":"c3","type":"Waypoint","waypoints":[{"latitude":true,"longitude":120}]})", cmd, error));
    assert(!plane::communication::from_payload(
        R"({"commandId":"c4","type":"Waypoint","waypoints":[{"height":20}]})", cmd, error));
    assert(!plane::communication::from_payload(
        R"({"commandId":"c5","type":"Waypoint","waypoints":[{"latitude":95.0,"longitude":120.0}]})", cmd, error));

    // MidcourseState 超过 64 点上限及缺少/非法 taskId 必须拒绝。
    plane::common::MidcourseState too_many_points;
    too_many_points.taskId = "task-1";
    too_many_points.trajectory_point_count = 65;
    too_many_points.trajectory_points.resize(65);
    std::string too_many_payload;
    assert(!plane::communication::to_payload(too_many_points, too_many_payload, error));
    plane::common::MidcourseState decoded_mid;
    assert(!plane::communication::from_payload(
        R"({"taskId":"task-1","seq":1,"ned_origin":{},"target_age_s":0,"phase":"Unknown","handover_feasible":false,"handover_geo":{},"handover_vel_ned_m_s":[0,0,0],"handover_t_h_s":0,"eta_s":-1,"handover_ready":false,"trajectory_kind":"None","trajectory_id":0,"trajectory_t_s":0,"trajectory_duration_s":0,"trajectory_point_count":65,"trajectory_points":[]})",
        decoded_mid, error));
    assert(!plane::communication::from_payload(
        R"({"seq":1,"ned_origin":{},"target_age_s":0,"phase":"Unknown","handover_feasible":false,"handover_geo":{},"handover_vel_ned_m_s":[0,0,0],"handover_t_h_s":0,"eta_s":-1,"handover_ready":false,"trajectory_kind":"None","trajectory_id":0,"trajectory_t_s":0,"trajectory_duration_s":0,"trajectory_point_count":0,"trajectory_points":[]})",
        decoded_mid, error));
    assert(!plane::communication::from_payload(
        R"({"taskId":false,"seq":1,"ned_origin":{},"target_age_s":0,"phase":"Unknown","handover_feasible":false,"handover_geo":{},"handover_vel_ned_m_s":[0,0,0],"handover_t_h_s":0,"eta_s":-1,"handover_ready":false,"trajectory_kind":"None","trajectory_id":0,"trajectory_t_s":0,"trajectory_duration_s":0,"trajectory_point_count":0,"trajectory_points":[]})",
        decoded_mid, error));

    // VehicleState 拒绝布尔字段伪装数字，保留 null 容忍。
    assert(!plane::communication::from_payload(
        R"({"planeId":"uav-bool","geoPos":{"latitude":true,"longitude":120}})", decoded, error));
    assert(!plane::communication::from_payload(R"({"planeId":"uav-geo-arr","geoPos":[]})", decoded, error));

    // encode_envelope 返回 bool：合法消息成功，非法枚举返回 false 不抛异常。
    plane::common::Message valid_env{"uav1", "msg-1", plane::common::MessageType::Ack, R"({"ackMessageId":"x"})"};
    std::string wire;
    assert(plane::communication::encode_envelope(valid_env, wire, error));
    plane::common::Message invalid_env = valid_env;
    invalid_env.type = static_cast<plane::common::MessageType>(999);
    assert(!plane::communication::encode_envelope(invalid_env, wire, error));

    // PodCommand 长短焦切换指令无附加字段编解码往返。
    for (const auto pod_type :
         {plane::common::PodCommandType::SwitchToWideLens, plane::common::PodCommandType::SwitchToTeleLens}) {
        std::string pod_payload;
        assert(plane::communication::to_payload(plane::common::PodCommand{pod_type}, pod_payload, error));
        plane::common::PodCommand decoded_pod;
        assert(plane::communication::from_payload(pod_payload, decoded_pod, error));
        assert(decoded_pod.type == pod_type);
    }

    return 0;
}
