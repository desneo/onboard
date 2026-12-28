#pragma once

#include <behaviortree_cpp/action_node.h>
#include <spdlog/spdlog.h>

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>

#include "core/config.h"
#include "core/time_utils.h"
#include "flight_control/flight_control_api.h"
#include "state/state_store_api.h"

namespace plane::task {

/// 飞控动作节点基类：分发一次、轮询完成，默认统一超时（SPEC §5.8 以实际状态判定）。
class FlightActionNode : public BT::StatefulActionNode {
   public:
    FlightActionNode(const std::string& name, const BT::NodeConfig& config,
                     plane::flight_control::FlightControlApi* flight_control, plane::state::StateStoreApi* state_store,
                     const plane::core::AppConfig* app_config)
        : BT::StatefulActionNode(name, config),
          flight_control_(flight_control),
          state_store_(state_store),
          app_config_(app_config) {}

    static constexpr char kFailureDetail[] = "failure_detail";
    static constexpr char kFailureRetryable[] = "failure_retryable";

   protected:
    BT::NodeStatus onStart() override {
        tick_count_ = 1;
        dispatched_ = false;
        pending_dispatch_failure_.reset();
        failure_detail_.clear();
        failure_retryable_ = false;
        if (config().blackboard) {
            config().blackboard->set(kFailureDetail, std::string{});
            config().blackboard->set(kFailureRetryable, false);
        }
        return start_action();
    }

    BT::NodeStatus onRunning() override {
        ++tick_count_;
        if (!bypass_control_gate() && !flight_control_->control_can_advance()) {
            return BT::NodeStatus::RUNNING;
        }
        if (pending_dispatch_failure_) {
            const std::string detail = std::move(*pending_dispatch_failure_);
            pending_dispatch_failure_.reset();
            record_failure(detail);
            SPDLOG_ERROR("{}", failure_detail_);
            return BT::NodeStatus::FAILURE;
        }
        if (!dispatched_) {
            return start_action();
        }
        if (timeout_enabled() && plane::core::now_ms() - start_ms_ > node_timeout_ms()) {
            record_failure("节点 " + name() + " 超时（" + std::to_string(node_timeout_ms()) + " 毫秒）");
            SPDLOG_ERROR("{}", failure_detail_);
            onTimeout();
            return BT::NodeStatus::FAILURE;
        }
        return report_status(checkFinish());
    }

    void onHalted() override { SPDLOG_INFO("节点 {} 已中止", name()); }

    /// 默认受飞控控制门控约束；StopMotor/Disarm 第一优先级节点覆写返回 true 穿透门控。
    virtual bool bypass_control_gate() const { return false; }

    /// 默认启用超时；需要持续等待实际完成的节点可覆写。
    virtual bool timeout_enabled() const { return true; }

    /// 节点超时时的资源清理钩子。
    virtual void onTimeout() {}

    /// 节点超时；默认取全局配置，长阶段节点可覆写（M10）。
    virtual std::int64_t node_timeout_ms() const { return app_config_->bt_node_timeout_ms; }

    virtual bool dispatch(std::string& error) = 0;
    virtual BT::NodeStatus checkFinish() = 0;
    virtual void log_running_progress() const {}

    static bool has_loggable_altitude(const plane::common::VehicleState& state) {
        return state.fcLinkState == "connected" && std::isfinite(state.geoPos.height) &&
               std::isfinite(state.geoPos.altitude);
    }

    void log_altitude_and_mode_progress() const {
        const auto state = state_store_->own_state();
        const auto status = flight_control_->flight_status();
        if (has_loggable_altitude(state)) {
            SPDLOG_INFO("节点 {} 运行中，geoPos.height={:.1f} geoPos.altitude={:.1f} flight_mode={}", name(),
                        state.geoPos.height, state.geoPos.altitude, status.flight_mode);
        } else {
            SPDLOG_INFO("节点 {} 运行中，位置遥测不可用，flight_mode={}", name(), status.flight_mode);
        }
    }

    /// 检查飞控连接状态与下发代次一致性：断链期间保持 RUNNING，确认断链重连后判败。
    std::optional<BT::NodeStatus> check_same_link(const plane::flight_control::FlightStatus& status,
                                                  const char* action_label) {
        if (!status.connected) {
            return BT::NodeStatus::RUNNING;
        }
        if (dispatch_link_generation_ != 0 && status.link_generation != dispatch_link_generation_) {
            record_failure(std::string(action_label) + "执行期间飞控已断链重连（link_generation=" +
                           std::to_string(status.link_generation) + "）");
            return BT::NodeStatus::FAILURE;
        }
        return std::nullopt;
    }

    /// 保存业务根因，供执行引擎在失败时上报；日志不承担跨模块传递详情。
    void record_failure(const std::string& detail, bool retryable = false) {
        failure_detail_ = detail;
        failure_retryable_ = retryable;
        if (config().blackboard) {
            config().blackboard->set(kFailureDetail, detail);
            config().blackboard->set(kFailureRetryable, retryable);
        }
    }

    plane::flight_control::FlightControlApi* flight_control_;
    plane::state::StateStoreApi* state_store_;
    const plane::core::AppConfig* app_config_;

   private:
    BT::NodeStatus start_action() {
        if (!bypass_control_gate() && !flight_control_->control_can_advance()) {
            return BT::NodeStatus::RUNNING;
        }
        start_ms_ = plane::core::now_ms();
        dispatch_link_generation_ = flight_control_->flight_status().link_generation;
        if (config().blackboard) {
            config().blackboard->set("current_node", std::string(name()));
        }
        std::string error;
        dispatched_ = dispatch(error);
        if (!bypass_control_gate() && !flight_control_->control_can_advance()) {
            if (!dispatched_) {
                // 若核对窗口结束后恢复执行权，不静默重复派发已失败的动作。
                pending_dispatch_failure_ =
                    "节点 " + name() + " 分发失败：" + (error.empty() ? "未提供原因" : error);
            }
            return BT::NodeStatus::RUNNING;
        }
        if (!dispatched_) {
            record_failure("节点 " + name() + " 分发失败：" + (error.empty() ? "未提供原因" : error),
                           failure_retryable_);
            SPDLOG_ERROR("{}", failure_detail_);
            return BT::NodeStatus::FAILURE;
        }
        return report_status(checkFinish());
    }

    /// 按节点 tick 次数记录运行进度，成功和失败时记录节点结果。
    BT::NodeStatus report_status(BT::NodeStatus status) {
        switch (status) {
            case BT::NodeStatus::RUNNING: {
                const int rate_hz = app_config_->bt_update_rate_hz;
                if (rate_hz > 0 && tick_count_ % (kRunningLogIntervalSeconds * rate_hz) == 0) {
                    log_running_progress();
                }
                break;
            }
            case BT::NodeStatus::SUCCESS:
                SPDLOG_INFO("节点 {} 执行成功", name());
                break;
            case BT::NodeStatus::FAILURE:
                if (failure_detail_.empty()) record_failure("节点 " + name() + " 执行失败");
                SPDLOG_ERROR("节点 {} 执行失败", name());
                break;
            default:
                break;
        }
        return status;
    }

    static constexpr std::uint64_t kRunningLogIntervalSeconds = 5;
    std::int64_t start_ms_ = 0;
    std::uint64_t tick_count_ = 0;
    std::uint64_t dispatch_link_generation_ = 0;
    bool dispatched_ = false;
    std::optional<std::string> pending_dispatch_failure_;
    std::string failure_detail_;
    bool failure_retryable_ = false;
};

}  // namespace plane::task
