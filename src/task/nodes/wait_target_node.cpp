#include "task/nodes/wait_target_node.h"

#include <spdlog/spdlog.h>

#include <string>
#include <utility>
#include <vector>

#include "core/time_utils.h"

namespace plane::task {

bool WaitTargetNode::dispatch(std::string&) {
    start_ms_ = plane::core::now_ms();
    SPDLOG_INFO("等待中制导首帧雷达信息: trackId={} task_start_revision={} target_timeout_ms={}",
                context_->targetTrackId.empty() ? "<自动>" : context_->targetTrackId,
                context_->targetHistoryStartRevision, app_config_->midcourse_target_timeout_ms);
    return true;
}

BT::NodeStatus WaitTargetNode::checkFinish() {
    const std::int64_t now = plane::core::now_ms();
    std::string track_id = context_->targetTrackId;
    plane::target::GcsTargetUpdates updates;
    if (!track_id.empty()) {
        updates = target_store_->gcs_target_updates_after(track_id, context_->targetHistoryStartRevision);
    } else {
        std::vector<std::pair<std::string, plane::target::GcsTargetUpdates>> candidates;
        for (const auto& target : target_store_->gcs_targets()) {
            auto candidate =
                target_store_->gcs_target_updates_after(target.trackId, context_->targetHistoryStartRevision);
            if (!candidate.history.empty()) {
                candidates.emplace_back(target.trackId, std::move(candidate));
            }
        }
        if (candidates.size() > 1) {
            record_failure(fmt::format("等待中制导首帧失败: targetTrackId 为空且本次任务有效靶机目标数不为 1，"
                                       "候选数量={}",
                                       candidates.size()));
            return BT::NodeStatus::FAILURE;
        }
        if (candidates.size() == 1) {
            track_id = candidates.front().first;
            updates = std::move(candidates.front().second);
            context_->targetTrackId = track_id;
            target_store_->lock_required_gcs_target(track_id);
            SPDLOG_INFO("中制导自动锁定唯一靶机目标: trackId={}", track_id);
        }
    }

    const bool target_is_fresh = updates.last_received_ms &&
                                 now - *updates.last_received_ms <= app_config_->midcourse_target_timeout_ms;
    if (!updates.history.empty() && target_is_fresh) {
        const auto& first = updates.history.front();
        SPDLOG_INFO("中制导首帧雷达信息就绪: trackId={} timestamp_ms={} task_start_revision={}", track_id,
                    first.timestamp_ms, context_->targetHistoryStartRevision);
        return BT::NodeStatus::SUCCESS;
    }

    const std::int64_t wait_age_ms = now - start_ms_;
    if (wait_age_ms > app_config_->midcourse_target_timeout_ms) {
        const std::int64_t target_age_ms = updates.last_received_ms ? now - *updates.last_received_ms : wait_age_ms;
        const char* reason = updates.last_received_ms ? "目标更新中断" : "本次任务从未收到";
        record_failure(fmt::format(
            "等待中制导首帧雷达信息超时: trackId={} 未更新时长={}毫秒 target_timeout_ms={}（{}）",
            track_id.empty() ? "<自动>" : track_id, target_age_ms, app_config_->midcourse_target_timeout_ms,
            reason));
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
}

bool WaitTargetNode::timeout_enabled() const { return false; }

}  // namespace plane::task
