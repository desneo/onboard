#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include <sstream>

#include "state/state_events.h"
#include "state/state_store.h"

int main() {
    std::ostringstream output;
    auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(output);
    auto logger = std::make_shared<spdlog::logger>("test", sink);
    logger->set_level(spdlog::level::trace);
    spdlog::set_default_logger(logger);

    plane::core::EventBus event_bus;
    plane::core::AppConfig config;
    plane::state::StateStore store(event_bus, config);
    int updates = 0;
    event_bus.subscribe<plane::common::VehicleState>(plane::state::events::kPeerStateChanged,
                                                    [&](const plane::common::VehicleState&) { ++updates; });
    plane::common::VehicleState state;
    state.planeId = "test-peer";
    for (int index = 0; index < 100; ++index) {
        state.airspeed_m_s = static_cast<float>(index);
        store.update_peer_state(state);
    }
    plane::common::VehicleState latest;
    if (updates != 100 || !store.peer_state(state.planeId, latest) || latest.airspeed_m_s != 99.0F) return 1;
    logger->flush();
    if (!output.str().empty()) return 2;

    int link_updates = 0;
    bool latest_connected = false;
    event_bus.subscribe<plane::state::GcsLinkState>(
        plane::state::events::kGcsLinkChanged,
        [&](const plane::state::GcsLinkState& link) {
            ++link_updates;
            latest_connected = link.connected;
        });
    store.set_gcs_link_connected(true);
    store.set_gcs_link_connected(true);
    if (!store.gcs_link().connected || link_updates != 1 || !latest_connected) return 3;
    store.set_gcs_link_connected(false);
    store.set_gcs_link_connected(false);
    if (store.gcs_link().connected || link_updates != 2 || latest_connected) return 4;
    logger->flush();
    const std::string logs = output.str();
    if (logs.find("地面站链路状态: 已连接") == std::string::npos ||
        logs.find("地面站链路状态: 已断开") == std::string::npos) {
        return 5;
    }

    int own_events = 0;
    event_bus.subscribe<plane::common::VehicleState>(
        plane::state::events::kOwnStateChanged, [&](const plane::common::VehicleState&) { ++own_events; });

    // 绑定直读 provider 后，own_state() 零中间拷贝直接返回最新源状态，且读取/源更新不产生多余日志或事件。
    plane::common::VehicleState live_source;
    live_source.planeId = "uav-self";
    live_source.fcLinkState = "connected";
    live_source.voltage_v = 24.5F;
    store.set_own_state_provider([&]() { return live_source; });

    for (int index = 1; index <= 50; ++index) {
        live_source.vn_m_s = static_cast<float>(index);
        live_source.yaw_deg = static_cast<float>(index) * 0.5F;
    }
    const auto snapshot = store.own_state();
    if (own_events != 0 || snapshot.fcLinkState != "connected" || snapshot.vn_m_s != 50.0F ||
        snapshot.yaw_deg != 25.0F || snapshot.voltage_v != 24.5F) {
        return 6;
    }

    // 停止后自动解绑 provider，回退读取本地缓存。
    store.stop();
    plane::common::VehicleState fallback;
    fallback.planeId = "uav-fallback";
    fallback.fcLinkState = "disconnected";
    fallback.voltage_v = 20.5F;
    store.update_own_state(fallback);
    if (own_events != 1 || store.own_state().planeId != "uav-fallback" || store.own_state().voltage_v != 20.5F) {
        return 7;
    }
    return 0;
}
