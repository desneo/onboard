#include "task/task_execution_engine.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <chrono>
#include <exception>
#include <magic_enum/magic_enum.hpp>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "task/command_tree_plan.h"
#include "task/nodes/adjust_height_node.h"
#include "task/nodes/arm_node.h"
#include "task/nodes/disarm_node.h"
#include "task/nodes/e2e_node.h"
#include "task/nodes/hover_node.h"
#include "task/nodes/land_node.h"
#include "task/nodes/midcourse_node.h"
#include "task/nodes/mission_node.h"
#include "task/nodes/rtl_node.h"
#include "task/nodes/self_check_node.h"
#include "task/nodes/stop_motor_node.h"
#include "task/nodes/takeoff_node.h"
#include "task/nodes/terminal_guidance_node.h"
#include "task/nodes/wait_target_node.h"
#include "task/task_events.h"

namespace plane::task {
namespace {

std::string sequence_structure(const std::vector<std::string>& node_names) {
    std::string structure = "顺序执行[";
    for (std::size_t index = 0; index < node_names.size(); ++index) {
        if (index > 0) {
            structure += " -> ";
        }
        structure += node_names[index];
    }
    structure += "]";
    return structure;
}

}  // namespace

TaskExecutionEngine::TaskExecutionEngine(plane::core::EventBus& event_bus, const plane::core::AppConfig& config,
                                         plane::flight_control::FlightControlApi& flight_control,
                                         plane::state::StateStoreApi& state_store,
                                         plane::core::SystemParamApi& system_param,
                                         plane::target::TargetStoreApi& target_store,
                                         plane::camera::CameraControlApi& camera_control)
    : event_bus_(event_bus),
      config_(config),
      flight_control_(flight_control),
      state_store_(state_store),
      system_param_(system_param),
      target_store_(target_store),
      camera_control_(camera_control),
      e2e_controller_(config, flight_control, state_store, target_store, camera_control),
      midcourse_controller_(
          event_bus, config, flight_control, state_store, target_store, camera_control,
          MidcourseController::E2eHandoverHooks{
              /*begin_prewarm=*/[this](const std::string& locked_track_id, std::uint64_t target_revision,
                                       std::string& error) {
                  return e2e_controller_.begin_prewarm(locked_track_id, target_revision, error);
              },
              /*poll_healthy=*/[this](std::string& error) {
                  return e2e_controller_.poll(error) != E2eController::Status::Failure;
              },
              /*prewarm_ready=*/[this](std::int64_t* elapsed_ms_out) {
                  return e2e_controller_.prewarm_ready(elapsed_ms_out);
              },
              /*handoff_auto_lock=*/[this](bool auto_lock_requested) {
                  e2e_controller_.handoff_auto_lock(auto_lock_requested);
              },
          }) {}

TaskExecutionEngine::~TaskExecutionEngine() { halt_tree(); }

std::string TaskExecutionEngine::name() const { return "任务执行引擎"; }

bool TaskExecutionEngine::init() {
    SPDLOG_INFO("模块初始化完成: {}", name());
    return true;
}

bool TaskExecutionEngine::start() {
    midcourse_controller_.start();
    SPDLOG_INFO("模块启动完成: {}", name());
    return true;
}

void TaskExecutionEngine::stop() { stop_control(true, true); }

void TaskExecutionEngine::release() {}

std::optional<plane::common::MidcourseState> TaskExecutionEngine::midcourse_state() const {
    return midcourse_controller_.latest_state();
}

void TaskExecutionEngine::launch_tree(std::uint64_t execution_id, BT::Tree tree, const std::string& tree_name,
                                      const std::string& tree_structure) {
    tree_ = std::move(tree);
    current_tree_name_ = tree_name;
    tree_ready_ = true;
    current_node_.clear();
    SPDLOG_INFO("行为树结构: currentBehaviorTree={} tree_structure={}", current_tree_name_, tree_structure);
    execution_id_ = execution_id;
    flight_control_.begin_control(execution_id_);
    ticking_ = true;
    tick_thread_ = std::thread([this]() { tick_loop(); });
}

bool TaskExecutionEngine::start(std::uint64_t execution_id, const plane::common::TaskInfo& task, std::string& error) {
    if (task.taskCode != plane::common::TaskCode::AntiUav) {
        error = "不支持的任务类型";
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const plane::flight_control::FlightStatus flight_status = flight_control_.flight_status();
    const auto guidance_mode = config_.anti_uav_guidance_mode;
    const std::vector<std::string> node_names = anti_uav_node_names(flight_status, guidance_mode);

    BT::Tree tree;
    try {
        tree = build_task_tree(node_names);
    } catch (const std::exception& e) {
        error = std::string("AntiUav 行为树创建失败: ") + e.what();
        return false;
    }
    SPDLOG_INFO("AntiUav 任务已创建: taskId={} guidance_mode={} targetTrackId={} targetHistory.size={}", task.taskId,
                plane::core::anti_uav_guidance_mode_name(guidance_mode),
                task.targetTrackId.empty() ? "<自动>" : task.targetTrackId, task.targetHistory.size());
    task_context_.targetTrackId = task.targetTrackId;
    task_context_.targetHistoryStartRevision =
        target_store_.prepare_task_targets(task.targetTrackId, task.targetHistory);
    command_context_.takeoffHeight_m = static_cast<float>(system_param_.current().safeHeight_m);
    is_task_tree_ = true;
    active_guidance_mode_ = guidance_mode;
    target_store_.set_required_gcs_target(task.targetTrackId);
    target_requirement_active_ = true;
    launch_tree(execution_id, std::move(tree), "AntiUav", sequence_structure(node_names));
    return true;
}

bool TaskExecutionEngine::start_command(std::uint64_t execution_id, const plane::common::Command& command,
                                        std::string& error) {
    cancel_target_requirement();
    std::lock_guard<std::mutex> lock(mutex_);
    command_context_.commandId = command.commandId;
    command_context_.type = command.type;
    command_context_.waypoints = command.waypoints;
    float height = command.type == plane::common::CommandType::Takeoff ? command.takeoffHeight_m : 0.0F;
    if (height <= 0.0F) {
        height = static_cast<float>(system_param_.current().safeHeight_m);
        if (command.type == plane::common::CommandType::Takeoff) {
            SPDLOG_INFO("起飞指令未指定高度，使用安全高度: {:.1f} 米", height);
        }
    }
    command_context_.takeoffHeight_m = height;

    const plane::flight_control::FlightStatus flight_status = flight_control_.flight_status();
    const std::vector<std::string> node_names = command_node_names(command_context_.type, flight_status);
    BT::Tree tree;
    try {
        tree = build_command_tree(node_names);
    } catch (const std::exception& e) {
        error = std::string("指令行为树创建失败: ") + e.what();
        return false;
    }
    is_task_tree_ = false;
    active_guidance_mode_ = plane::core::AntiUavGuidanceMode::Midcourse;
    launch_tree(execution_id, std::move(tree), std::string("cmd-") + std::string(magic_enum::enum_name(command.type)),
                sequence_structure(node_names));
    SPDLOG_INFO("指令行为树已创建: currentBehaviorTree={} commandId={}", current_tree_name_, command.commandId);
    return true;
}

BT::Tree TaskExecutionEngine::build_command_tree(const std::vector<std::string>& node_names) {
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<ArmNode>("Arm", &flight_control_, &state_store_, &config_);
    factory.registerNodeType<DisarmNode>("Disarm", &flight_control_, &state_store_, &config_);
    factory.registerNodeType<SelfCheckNode>("SelfCheck", &flight_control_, &ticking_);
    factory.registerNodeType<TakeoffNode>("Takeoff", &flight_control_, &state_store_, &config_, &system_param_,
                                          &command_context_, /*log_position_progress=*/true);
    factory.registerNodeType<LandNode>("Land", &flight_control_, &state_store_, &config_);
    factory.registerNodeType<RtlNode>("RTL", &flight_control_, &state_store_, &config_);
    factory.registerNodeType<HoverNode>("Hover", &flight_control_, &state_store_, &config_);
    factory.registerNodeType<StopMotorNode>("StopMotor", &flight_control_, &state_store_, &config_);
    factory.registerNodeType<AdjustHeightNode>("AdjustHeight", &flight_control_, &state_store_, &config_,
                                               &command_context_);
    factory.registerNodeType<MissionNode>("Mission", &flight_control_, &state_store_, &config_, &command_context_);

    auto subtree = std::make_shared<BT::Tree::Subtree>();
    subtree->blackboard = BT::Blackboard::create();
    subtree->tree_ID = "command";
    subtree->instance_name = "command";

    BT::NodeConfig node_config;
    node_config.blackboard = subtree->blackboard;

    // 统一以 Sequence 为根，保证根为控制节点；单指令仅含 1 个动作节点。
    auto make_sequence = [&](const std::vector<std::string>& node_names) {
        auto root = factory.instantiateTreeNode("Sequence", "Sequence", node_config);
        auto* control = dynamic_cast<BT::ControlNode*>(root.get());
        subtree->nodes.push_back(std::move(root));
        for (const std::string& node_name : node_names) {
            auto node = factory.instantiateTreeNode(node_name, node_name, node_config);
            control->addChild(node.get());
            subtree->nodes.push_back(std::move(node));
        }
    };

    make_sequence(node_names);

    BT::Tree tree;
    tree.subtrees.push_back(subtree);
    tree.initialize();
    return tree;
}

BT::Tree TaskExecutionEngine::build_task_tree(const std::vector<std::string>& node_names) {
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<ArmNode>("Arm", &flight_control_, &state_store_, &config_);
    factory.registerNodeType<TakeoffNode>("Takeoff", &flight_control_, &state_store_, &config_, &system_param_,
                                          &command_context_);
    factory.registerNodeType<WaitTargetNode>("WaitTarget", &flight_control_, &state_store_, &config_, &task_context_,
                                             &target_store_);
    factory.registerNodeType<MidcourseNode>("Midcourse", &flight_control_, &state_store_, &config_, &task_context_,
                                            &midcourse_controller_);
    factory.registerNodeType<TerminalGuidanceNode>("TerminalGuidance", &flight_control_, &state_store_, &config_);
    factory.registerNodeType<E2eNode>("E2e", &flight_control_, &state_store_, &config_, &task_context_,
                                      &e2e_controller_);

    auto subtree = std::make_shared<BT::Tree::Subtree>();
    subtree->blackboard = BT::Blackboard::create();
    subtree->tree_ID = "anti-uav";
    subtree->instance_name = "anti-uav";

    BT::NodeConfig node_config;
    node_config.blackboard = subtree->blackboard;
    auto root = factory.instantiateTreeNode("Sequence", "Sequence", node_config);
    auto* control = dynamic_cast<BT::ControlNode*>(root.get());
    subtree->nodes.push_back(std::move(root));
    for (const std::string& node_name : node_names) {
        auto node = factory.instantiateTreeNode(node_name, node_name, node_config);
        control->addChild(node.get());
        subtree->nodes.push_back(std::move(node));
    }

    BT::Tree tree;
    tree.subtrees.push_back(subtree);
    tree.initialize();
    return tree;
}

bool TaskExecutionEngine::abort(bool acknowledge_takeover) {
    return stop_control(acknowledge_takeover, false);
}

bool TaskExecutionEngine::stop_control(bool acknowledge_takeover, bool restore_self_check) {
    halt_tree(restore_self_check);
    if (!is_self_check_tree()) {
        cleanup_control();
    }
    if (execution_id_ != 0 && !flight_control_.end_control(execution_id_, acknowledge_takeover)) {
        return false;
    }
    execution_id_ = 0;
    return true;
}

bool TaskExecutionEngine::control_can_advance() const { return flight_control_.control_can_advance(); }

bool TaskExecutionEngine::is_self_check_tree() const {
    return !is_task_tree_ && command_context_.type == plane::common::CommandType::SelfCheck;
}

void TaskExecutionEngine::halt_tree(bool restore_self_check) {
    const bool was_ticking = ticking_.exchange(false);
    // 飞控回执可能仍在等待，先取消目标需求，避免等待线程退出期间继续提示。
    cancel_target_requirement();
    if (tick_thread_.joinable()) {
        tick_thread_.join();
    }
    bool had_tree = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        had_tree = tree_ready_;
        if (tree_ready_) {
            if (restore_self_check && was_ticking && is_self_check_tree()) {
                for (const auto& node : tree_.subtrees.front()->nodes) {
                    if (auto* self_check = dynamic_cast<SelfCheckNode*>(node.get())) {
                        self_check->restore_on_shutdown();
                        break;
                    }
                }
            }
            tree_.haltTree();
        }
        tree_ready_ = false;
        current_node_.clear();
    }
    if (had_tree) {
        SPDLOG_INFO("任务中止，行为树已停止");
    }
}

void TaskExecutionEngine::tick_loop() {
    const std::chrono::duration<double> interval{config_.bt_tick_period_s()};
    while (ticking_) {
        if (!flight_control_.control_can_advance()) {
            std::this_thread::sleep_for(interval);
            continue;
        }
        BT::NodeStatus status = BT::NodeStatus::IDLE;
        bool changed = false;
        bool exception_thrown = false;
        bool is_self_check = false;
        std::string exception_text;
        std::string result_detail;
        std::string node;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!tree_ready_) {
                break;
            }
            is_self_check = is_self_check_tree();
            try {
                status = tree_.tickOnce();
            } catch (const std::exception& e) {
                exception_thrown = true;
                exception_text = e.what();
            }
            if (!tree_.subtrees.empty() && tree_.subtrees.front()->blackboard) {
                const auto& blackboard = tree_.subtrees.front()->blackboard;
                const bool has_node = blackboard->get("current_node", node);
                if (has_node && !node.empty() && node != current_node_) {
                    current_node_ = node;
                    changed = true;
                }
                if (!exception_thrown && is_self_check &&
                    (status == BT::NodeStatus::SUCCESS || status == BT::NodeStatus::FAILURE)) {
                    if (!blackboard->get(SelfCheckNode::kResultDetail, result_detail)) {
                        status = BT::NodeStatus::FAILURE;
                        result_detail = "未获得自检结果详情，未确认恢复上锁";
                    }
                } else if (!exception_thrown && status == BT::NodeStatus::FAILURE) {
                    static_cast<void>(blackboard->get(FlightActionNode::kFailureDetail, result_detail));
                }
            }
        }
        if (!ticking_) {
            return;
        }
        if (changed) publish_progress(node);
        if (exception_thrown) {
            if (is_self_check) {
                exception_text += "，未确认恢复上锁";
            }
            finish(plane::common::TaskStatus::Failed, "行为树异常: " + exception_text);
            return;
        }
        if (status == BT::NodeStatus::SUCCESS) {
            finish(plane::common::TaskStatus::Completed, result_detail);
            return;
        }
        if (status == BT::NodeStatus::FAILURE) {
            finish(plane::common::TaskStatus::Failed,
                   result_detail.empty() ? "节点执行失败: " + node : result_detail);
            return;
        }
        std::this_thread::sleep_for(interval);
    }
}

void TaskExecutionEngine::publish_progress(const std::string& node) {
    if (plane::core::anti_uav_uses_e2e(active_guidance_mode_) && node == "E2e") {
        // 进入 E2e 阶段后允许雷达断更由光学与内部世界模型接续，不再输出 2 秒缺目标刷屏提示。
        cancel_target_requirement();
    }
    TaskProgress progress;
    progress.execution_id = execution_id_;
    progress.currentBehaviorTree = current_tree_name_;
    progress.currentNode = node;
    event_bus_.publish(events::kExecutionProgress, progress);
    SPDLOG_INFO("任务执行进度: currentBehaviorTree={} currentNode={}", current_tree_name_, node);
}

void TaskExecutionEngine::finish(plane::common::TaskStatus status, const std::string& detail) {
    ticking_ = false;
    cancel_target_requirement();
    if (!is_self_check_tree()) {
        cleanup_control();
    }
    if (!flight_control_.end_control(execution_id_)) {
        return;
    }
    TaskEngineResult result;
    result.execution_id = execution_id_;
    result.status = status;
    result.detail = detail;
    result.currentBehaviorTree = current_tree_name_;
    result.currentNode = current_node_;
    event_bus_.publish(events::kEngineResult, result);
    SPDLOG_INFO("行为树结束: currentBehaviorTree={} status={} detail={}", current_tree_name_,
                std::string(magic_enum::enum_name(status)), detail);
}

void TaskExecutionEngine::cleanup_control() {
    if (is_task_tree_ && plane::core::anti_uav_uses_e2e(active_guidance_mode_)) {
        if (active_guidance_mode_ == plane::core::AntiUavGuidanceMode::MidcourseE2e) {
            midcourse_controller_.stop();
        }
        e2e_controller_.stop();
        camera_control_.set_task_auto_lock_enabled(false);
        flight_control_.clear_offboard();
        return;
    }
    if (is_task_tree_) {
        std::string error;
        const auto status_before_stop = flight_control_.terminal_guidance_status();
        const bool initial_state_was_not_started =
            status_before_stop &&
            status_before_stop->state == plane::flight_control::TerminalGuidanceState::NotStarted;
        const bool first_stop_sent = flight_control_.stop_terminal_guidance(error);
        std::optional<std::chrono::steady_clock::time_point> stop_sent_at;
        if (first_stop_sent) stop_sent_at = std::chrono::steady_clock::now();
        if (first_stop_sent) {
            SPDLOG_INFO("末制导 Stop 已下发，开始清理自动控制");
        } else if (!error.empty()) {
            SPDLOG_WARN("末制导 Stop 首次下发失败: {}", error);
        }
        camera_control_.set_task_auto_lock_enabled(false);
        midcourse_controller_.stop();
        flight_control_.clear_offboard();

        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(config_.terminal_guidance_stop_timeout_ms);
        bool saw_non_not_started_after_stop = false;
        while (true) {
            const auto status = flight_control_.terminal_guidance_status();
            if (stop_sent_at && status && status->received_at >= *stop_sent_at &&
                status->state != plane::flight_control::TerminalGuidanceState::NotStarted) {
                saw_non_not_started_after_stop = true;
            }
            if (stop_sent_at && plane::flight_control::terminal_guidance_stop_confirmed(
                                    status, *stop_sent_at, initial_state_was_not_started,
                                    saw_non_not_started_after_stop)) {
                SPDLOG_INFO("末制导清理完成: state=NotStarted");
                return;
            }
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) {
                break;
            }
            std::this_thread::sleep_until(std::min(deadline, now + std::chrono::milliseconds(50)));
            std::string retry_error;
            if (flight_control_.stop_terminal_guidance(retry_error) && !stop_sent_at) {
                stop_sent_at = std::chrono::steady_clock::now();
            }
        }
        if (initial_state_was_not_started && !saw_non_not_started_after_stop && stop_sent_at) {
            SPDLOG_INFO("末制导 Stop 重发窗口完成: stop_timeout_ms={}",
                        config_.terminal_guidance_stop_timeout_ms);
        } else {
            SPDLOG_WARN("末制导 Stop 确认超时: stop_timeout_ms={}", config_.terminal_guidance_stop_timeout_ms);
        }
        return;
    }
    midcourse_controller_.stop();
    e2e_controller_.stop();
    flight_control_.clear_offboard();
}

void TaskExecutionEngine::cancel_target_requirement() {
    // Runtime 已停止模块后可先析构目标管理；已取消的需求不再访问该依赖。
    if (target_requirement_active_.exchange(false)) {
        target_store_.set_required_gcs_target(std::nullopt);
    }
}

}  // namespace plane::task
