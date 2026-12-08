#include "state/state_store.h"

#include <spdlog/spdlog.h>

#include <utility>

#include "state/state_events.h"

namespace plane::state {

StateStore::StateStore(plane::core::EventBus& event_bus, const plane::core::AppConfig& config)
    : event_bus_(event_bus) {
    own_.planeId = config.plane_id;
}

StateStore::~StateStore() { stop(); }

void StateStore::set_own_state_provider(OwnStateProvider provider) {
    std::unique_lock<std::shared_mutex> lock(mutex_);
    own_state_provider_ = std::move(provider);
}

std::string StateStore::name() const { return "无人机状态管理"; }

bool StateStore::init() {
    SPDLOG_INFO("模块初始化完成: {}", name());
    return true;
}

bool StateStore::start() {
    SPDLOG_INFO("模块启动完成: {}", name());
    return true;
}

void StateStore::stop() {
    std::unique_lock<std::shared_mutex> lock(mutex_);
    own_state_provider_ = nullptr;
}

void StateStore::release() {}

plane::common::VehicleState StateStore::own_state() const {
    OwnStateProvider provider;
    {
        std::shared_lock<std::shared_mutex> lock(mutex_);
        if (!own_state_provider_) {
            return own_;
        }
        provider = own_state_provider_;
    }
    return provider();
}

std::vector<plane::common::VehicleState> StateStore::peer_states() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    std::vector<plane::common::VehicleState> result;
    result.reserve(peers_.size());
    for (const auto& item : peers_) {
        result.push_back(item.second);
    }
    return result;
}

bool StateStore::peer_state(const std::string& plane_id, plane::common::VehicleState& out) const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    const auto it = peers_.find(plane_id);
    if (it == peers_.end()) {
        return false;
    }
    out = it->second;
    return true;
}

GcsLinkState StateStore::gcs_link() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    GcsLinkState link;
    link.connected = gcs_connected_;
    return link;
}

void StateStore::update_own_state(const plane::common::VehicleState& state) {
    {
        std::unique_lock<std::shared_mutex> lock(mutex_);
        own_ = state;
    }
    event_bus_.publish(events::kOwnStateChanged, state);
}

void StateStore::update_peer_state(const plane::common::VehicleState& state) {
    {
        std::unique_lock<std::shared_mutex> lock(mutex_);
        peers_[state.planeId] = state;
    }
    event_bus_.publish(events::kPeerStateChanged, state);
}

void StateStore::set_gcs_link_connected(bool connected) {
    std::lock_guard<std::mutex> transition_lock(gcs_transition_mutex_);
    {
        std::unique_lock<std::shared_mutex> lock(mutex_);
        if (gcs_connected_ == connected) {
            return;
        }
        gcs_connected_ = connected;
    }
    SPDLOG_INFO("地面站链路状态: {}", connected ? "已连接" : "已断开");
    event_bus_.publish(events::kGcsLinkChanged, GcsLinkState{connected});
}

}  // namespace plane::state
