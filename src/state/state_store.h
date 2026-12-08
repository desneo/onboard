#pragma once

#include <functional>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "core/config.h"
#include "core/event_bus.h"
#include "core/module.h"
#include "state/state_store_api.h"
#include "state/state_types.h"

namespace plane::state {

/// UAV 状态管理：本机状态直读代理，以及友机与地面站链路的统一存储与查询（ARCHITECTURE §11）。
class StateStore final : public plane::core::IModule, public StateStoreApi {
   public:
    using OwnStateProvider = std::function<plane::common::VehicleState()>;

    StateStore(plane::core::EventBus& event_bus, const plane::core::AppConfig& config);
    ~StateStore() override;

    /// 绑定本机最新状态源（通常为 FlightControlModule），使 own_state() 零中间拷贝直读。
    void set_own_state_provider(OwnStateProvider provider);

    std::string name() const override;
    bool init() override;
    bool start() override;
    void stop() override;
    void release() override;

    plane::common::VehicleState own_state() const override;
    std::vector<plane::common::VehicleState> peer_states() const override;
    bool peer_state(const std::string& plane_id, plane::common::VehicleState& out) const override;
    GcsLinkState gcs_link() const override;

    void update_own_state(const plane::common::VehicleState& state) override;
    void update_peer_state(const plane::common::VehicleState& state) override;
    void set_gcs_link_connected(bool connected) override;

   private:
    plane::core::EventBus& event_bus_;
    std::mutex gcs_transition_mutex_;
    mutable std::shared_mutex mutex_;
    OwnStateProvider own_state_provider_;
    plane::common::VehicleState own_;
    std::unordered_map<std::string, plane::common::VehicleState> peers_;
    bool gcs_connected_ = false;
};

}  // namespace plane::state
