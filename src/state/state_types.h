#pragma once

namespace plane::state {

/// 地面站通信链路状态（SPEC §3.3）。
struct GcsLinkState {
    bool connected = false;
};

}  // namespace plane::state
