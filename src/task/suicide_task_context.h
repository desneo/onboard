#pragma once

#include <cstdint>
#include <string>

#include "core/config.h"

namespace plane::task {

/// suicide 任务参数上下文（引擎持有，自动目标由首帧门控节点锁定）。
struct SuicideTaskContext {
    std::string taskId;         ///< TaskInfo.taskId
    std::string targetTrackId;  ///< TaskInfo.targetTrackId，可空
    std::uint64_t targetHistoryStartRevision = 0;  ///< 任务启动时的目标版本，之后的数据用于中制导初始化。
    plane::core::MidcourseHandoverSignal activeHandoverSignal =
        plane::core::MidcourseHandoverSignal::HandoverReady;  ///< 当前攻击轮次使用的中制导交班信号。
    int attackAttempt = 1;  ///< 当前攻击轮次（1=首轮，2=迎头失败后自动二次尾追）。
};

}  // namespace plane::task
