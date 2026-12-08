#pragma once

#include <string>
#include <vector>

#include "model/message.h"
#include "state/state_types.h"

namespace plane::state {

/// 状态管理对外稳定接口：查询 + 写入（写入仅供数据来源模块调用）。
class StateStoreApi {
   public:
    virtual ~StateStoreApi() = default;

    virtual plane::common::VehicleState own_state() const = 0;
    virtual std::vector<plane::common::VehicleState> peer_states() const = 0;
    virtual bool peer_state(const std::string& plane_id, plane::common::VehicleState& out) const = 0;
    virtual GcsLinkState gcs_link() const = 0;

    virtual void update_own_state(const plane::common::VehicleState& state) = 0;
    virtual void update_peer_state(const plane::common::VehicleState& state) = 0;
    virtual void set_gcs_link_connected(bool connected) = 0;
};

}  // namespace plane::state
