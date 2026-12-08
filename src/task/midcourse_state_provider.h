#pragma once

#include <optional>

#include "model/message.h"

namespace plane::task {

/// 中制导阶段算法遥测快照数据源。
class MidcourseStateProvider {
   public:
    virtual ~MidcourseStateProvider() = default;

    /// 仅在中制导有效运行且已产生算法遥测时返回快照；其余阶段返回 nullopt。
    virtual std::optional<plane::common::MidcourseState> midcourse_state() const = 0;
};

}  // namespace plane::task
