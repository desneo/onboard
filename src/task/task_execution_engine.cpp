#include "task/task_execution_engine.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <magic_enum/magic_enum.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "task/command_tree_plan.h"
#include "task/nodes/adjust_height_node.h"
#include "task/nodes/anti_uav_intercept_node.h"
#include "task/nodes/arm_node.h"
#include "task/nodes/disarm_node.h"
#include "task/nodes/e2e_node.h"
#include "task/nodes/hover_node.h"
#include "task/nodes/land_node.h"
#include "task/nodes/midcourse_node.h"
#include "task/nodes/mission_node.h"
#include "task/nodes/onboard_terminal_node.h"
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
      onboard_terminal_controller_(config, flight_control, camera_control),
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
              /*stop_prewarm=*/[this]() { e2e_controller_.stop(); },
          },
          MidcourseController::OnboardTerminalHooks{
              /*begin_standby=*/[this](std::string& error) {
                  return onboard_terminal_controller_.begin_standby(error);
              },
              /*poll_healthy=*/[this](std::string& error) {
                  return onboard_terminal_controller_.poll(error) != OnboardTerminalController::Status::Failure;
              },
              /*latest_status=*/[this]() { return onboard_terminal_controller_.latest_status(); },
              /*stop_standby=*/[this]() { onboard_terminal_controller_.stop(); },
          }),
      geofence_(GeofenceConfig{config.geofence_enabled, config.geofence_max_height_m}) {}

TaskExecutionEngine::~TaskExecutionEngine() {
    {
        std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
        halt_tree_locked();
    }
    midcourse_controller_.shutdown();
    onboard_terminal_controller_.stop();
    e2e_controller_.stop();
}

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

void TaskExecutionEngine::stop() {
    {
        std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
        stop_control_locked(AbortMode::Takeover, true);
    }
    midcourse_controller_.shutdown();
    onboard_terminal_controller_.stop();
    e2e_controller_.stop();
}

void TaskExecutionEngine::release() {}

std::optional<plane::common::MidcourseState> TaskExecutionEngine::midcourse_state() const {
    return midcourse_controller_.latest_state();
}

bool TaskExecutionEngine::allow_task_start(const plane::common::TaskInfo& task, std::string& reason) const {
    const auto flight_status = flight_control_.flight_status();
    const auto motion = flight_control_.own_motion_state();
    const double safe_height_m = system_param_.current().safeHeight_m;
    return geofence_.check_task_start(task, flight_status, motion, safe_height_m, reason);
}

bool TaskExecutionEngine::allow_command_start(const plane::common::Command& command, std::string& reason) const {
    const auto flight_status = flight_control_.flight_status();
    const auto motion = flight_control_.own_motion_state();
    const double safe_height_m = system_param_.current().safeHeight_m;
    return geofence_.check_command_start(command, flight_status, motion, safe_height_m, reason);
}

void TaskExecutionEngine::launch_tree_locked(std::uint64_t execution_id, BT::Tree tree, const std::string& tree_name,
                                             const std::string& tree_structure) {
    tree_ = std::move(tree);
    current_tree_name_ = tree_name;
    tree_ready_ = true;
    control_cleaned_ = false;
    current_node_.clear();
    last_active_node_.clear();
    SPDLOG_INFO("行为树结构: currentBehaviorTree={} tree_structure={}", current_tree_name_, tree_structure);
    execution_id_ = execution_id;
    active_execution_id_.store(execution_id_, std::memory_order_release);
    cleanup_aborted_.store(false, std::memory_order_release);
    flight_control_.begin_control(execution_id_);
    ticking_ = true;
    tick_thread_ = std::thread([this]() { tick_loop(); });
}

std::optional<std::uint64_t> TaskExecutionEngine::snapshot_target_revision() const {
    return target_store_.gcs_target_revision();
}

bool TaskExecutionEngine::start(std::uint64_t execution_id, const plane::common::TaskInfo& task, std::string& error) {
    return start_with_target_revision(execution_id, task, std::nullopt, error);
}

bool TaskExecutionEngine::start_with_target_revision(std::uint64_t execution_id, const plane::common::TaskInfo& task,
                                                     std::optional<std::uint64_t> queued_target_revision,
                                                     std::string& error) {
    if (task.taskCode != plane::common::TaskCode::AntiUav) {
        error = "不支持的任务类型";
        return false;
    }
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    const plane::flight_control::FlightStatus flight_status = flight_control_.flight_status();
    const auto guidance_mode = config_.anti_uav_guidance_mode;
    const std::vector<std::string> node_names = anti_uav_node_names(flight_status, guidance_mode);
    if (node_names.empty()) {
        error = "AntiUav 行为树节点列表为空";
        return false;
    }

    BT::Tree tree;
    try {
        tree = build_task_tree(node_names);
    } catch (const std::exception& e) {
        error = std::string("AntiUav 行为树创建失败: ") + e.what();
        return false;
    } catch (...) {
        error = "AntiUav 行为树创建失败: 未知异常";
        return false;
    }

    if (tick_thread_.joinable()) {
        halt_tree_locked();
    }
    std::lock_guard<std::mutex> lock(mutex_);
    SPDLOG_INFO("AntiUav 任务已创建: taskId={} guidance_mode={} targetTrackId={} targetHistory.size={}", task.taskId,
                plane::core::anti_uav_guidance_mode_name(guidance_mode),
                task.targetTrackId.empty() ? "<自动>" : task.targetTrackId, task.targetHistory.size());
    if (config_.fc_rc_smooth_takeover_enabled &&
        flight_control_.rc_smooth_takeover_switch_state() == plane::flight_control::RcSwitchState::Inactive) {
        SPDLOG_WARN(
            "启动任务时遥控器平滑接管通道已处于 0 位（channel={}），后续需先拨至 1 再拨回 0 "
            "才会触发平滑接管；紧急时仍可直接切手飞模式硬接管",
            config_.fc_rc_smooth_takeover_channel);
    }
    task_context_.taskId = task.taskId;
    task_context_.targetTrackId = task.targetTrackId;
    task_context_.targetHistoryStartRevision =
        target_store_.prepare_task_targets(task.targetTrackId, task.targetHistory, queued_target_revision);
    task_context_.activeHandoverSignal = config_.midcourse_handover_signal;
    task_context_.attackAttempt = 1;
    command_context_.takeoffHeight_m = static_cast<float>(system_param_.current().safeHeight_m);
    is_task_tree_ = true;
    active_guidance_mode_ = guidance_mode;
    geofence_.begin_task();
    target_store_.set_required_gcs_target(task.targetTrackId);
    target_requirement_active_ = true;
    launch_tree_locked(execution_id, std::move(tree), "AntiUav", sequence_structure(node_names));
    return true;
}

bool TaskExecutionEngine::start_command(std::uint64_t execution_id, const plane::common::Command& command,
                                        std::string& error) {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    const std::string_view type_name = magic_enum::enum_name(command.type);
    if (type_name.empty()) {
        error = "不支持的指令类型";
        return false;
    }
    float height = 0.0F;
    if (command.type == plane::common::CommandType::Takeoff) {
        if (!std::isfinite(command.takeoffHeight_m)) {
            error = "起飞高度必须为有限数";
            return false;
        }
        height = command.takeoffHeight_m;
    }
    if (height <= 0.0F) {
        height = static_cast<float>(system_param_.current().safeHeight_m);
        if (command.type == plane::common::CommandType::Takeoff) {
            if (!std::isfinite(height) || height <= 0.0F) {
                error = "安全起飞高度配置非法";
                return false;
            }
            SPDLOG_INFO("起飞指令未指定高度，使用安全高度: {:.1f} 米", height);
        }
    }

    const plane::flight_control::FlightStatus flight_status = flight_control_.flight_status();
    const std::vector<std::string> node_names = command_node_names(command.type, flight_status);
    if (node_names.empty()) {
        error = "不支持的指令类型";
        return false;
    }

    BT::Tree tree;
    try {
        tree = build_command_tree(node_names);
    } catch (const std::exception& e) {
        error = std::string("指令行为树创建失败: ") + e.what();
        return false;
    } catch (...) {
        error = "指令行为树创建失败: 未知异常";
        return false;
    }

    if (tick_thread_.joinable()) {
        halt_tree_locked();
    }
    const auto motion = flight_control_.own_motion_state();
    cancel_target_requirement();
    std::lock_guard<std::mutex> lock(mutex_);
    command_context_.commandId = command.commandId;
    command_context_.type = command.type;
    command_context_.waypoints = command.waypoints;
    command_context_.takeoffHeight_m = height;
    is_task_tree_ = false;
    active_guidance_mode_ = plane::core::AntiUavGuidanceMode::MidcoursePx4Terminal;
    const auto geofence_policy = geofence_.begin_command(command.type, motion);
    if (geofence_policy == Geofence::RuntimePolicy::ReturningBelow) {
        SPDLOG_INFO(
            "当前处于地理围栏上限以上（geoPos.height={:.1f} geofence.max_height_m={:.1f}），放行 {} 下降返回安全空域",
            motion.geoPos.height, config_.geofence_max_height_m, type_name);
    }
    launch_tree_locked(execution_id, std::move(tree), std::string("cmd-") + std::string(type_name),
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
        if (control == nullptr) {
            throw std::runtime_error("无法创建 Sequence 根节点");
        }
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
    factory.registerNodeType<OnboardTerminalNode>("OnboardTerminal", &flight_control_, &state_store_, &config_,
                                                  &onboard_terminal_controller_, &task_context_);
    factory.registerNodeType<E2eNode>("E2e", &flight_control_, &state_store_, &config_, &task_context_,
                                      &e2e_controller_);
    factory.registerNodeType<AntiUavInterceptNode>(
        "AntiUavIntercept", &flight_control_, &config_, &task_context_,
        [this](std::string& error) { return prepare_reattack_to_following(error); });

    auto subtree = std::make_shared<BT::Tree::Subtree>();
    subtree->blackboard = BT::Blackboard::create();
    subtree->tree_ID = "anti-uav";
    subtree->instance_name = "anti-uav";

    BT::NodeConfig node_config;
    node_config.blackboard = subtree->blackboard;
    auto root = factory.instantiateTreeNode("Sequence", "Sequence", node_config);
    auto* control = dynamic_cast<BT::ControlNode*>(root.get());
    if (control == nullptr) {
        throw std::runtime_error("无法创建 Sequence 根节点");
    }
    subtree->nodes.push_back(std::move(root));
    const bool has_two_stage_intercept = node_names.size() >= 2 && node_names[node_names.size() - 2] == "Midcourse";
    const std::size_t prefix_count = has_two_stage_intercept ? (node_names.size() - 2) : node_names.size();
    for (std::size_t index = 0; index < prefix_count; ++index) {
        const std::string& node_name = node_names[index];
        auto node = factory.instantiateTreeNode(node_name, node_name, node_config);
        control->addChild(node.get());
        subtree->nodes.push_back(std::move(node));
    }
    if (has_two_stage_intercept) {
        auto intercept = factory.instantiateTreeNode("AntiUavIntercept", "AntiUavIntercept", node_config);
        auto* intercept_control = dynamic_cast<BT::ControlNode*>(intercept.get());
        if (intercept_control == nullptr) {
            throw std::runtime_error("无法创建 AntiUavIntercept 控制节点");
        }
        control->addChild(intercept.get());
        subtree->nodes.push_back(std::move(intercept));
        for (std::size_t index = prefix_count; index < node_names.size(); ++index) {
            const std::string& node_name = node_names[index];
            auto node = factory.instantiateTreeNode(node_name, node_name, node_config);
            intercept_control->addChild(node.get());
            subtree->nodes.push_back(std::move(node));
        }
    }

    BT::Tree tree;
    tree.subtrees.push_back(subtree);
    tree.initialize();
    return tree;
}

bool TaskExecutionEngine::abort(bool acknowledge_takeover) {
    return abort_with_mode(acknowledge_takeover ? AbortMode::Takeover : AbortMode::Normal);
}

bool TaskExecutionEngine::abort_with_mode(AbortMode mode) {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    return stop_control_locked(mode, false);
}

void TaskExecutionEngine::cancel_cleanup() {
    cleanup_aborted_.store(true, std::memory_order_release);
    cleanup_wait_cv_.notify_all();
    flight_control_.abort_smooth_brake();
    const std::uint64_t exec_id = active_execution_id_.load(std::memory_order_acquire);
    if (exec_id != 0) {
        flight_control_.cancel_execution(exec_id);
    }
}

bool TaskExecutionEngine::stop_control_locked(AbortMode mode, bool restore_self_check) {
    const bool acknowledge_takeover = mode == AbortMode::Takeover || mode == AbortMode::Emergency;
    const bool hold_non_offboard = mode == AbortMode::HoldNonOffboard || mode == AbortMode::RcSmoothTakeover;
    const bool emergency = mode == AbortMode::Emergency;
    halt_tree_locked(restore_self_check || mode == AbortMode::RcSmoothTakeover);
    bool need_cleanup = false;
    bool is_task_tree = false;
    plane::core::AntiUavGuidanceMode guidance_mode = plane::core::AntiUavGuidanceMode::MidcoursePx4Terminal;
    std::string last_node;
    std::uint64_t exec_id = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        need_cleanup = !control_cleaned_ && !is_self_check_tree_locked() && !is_emergency_command_tree_locked();
        control_cleaned_ = true;
        is_task_tree = is_task_tree_;
        guidance_mode = active_guidance_mode_;
        last_node = last_active_node_;
        exec_id = execution_id_;
    }
    if (need_cleanup) {
        cleanup_control_for(is_task_tree, guidance_mode, last_node, hold_non_offboard, emergency);
    }
    if (exec_id != 0 && !flight_control_.end_control(exec_id, acknowledge_takeover)) {
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (execution_id_ == exec_id) {
            execution_id_ = 0;
            active_execution_id_.store(0, std::memory_order_release);
        }
    }
    return true;
}

bool TaskExecutionEngine::control_can_advance() const { return flight_control_.control_can_advance(); }

bool TaskExecutionEngine::is_self_check_tree_locked() const {
    return !is_task_tree_ && command_context_.type == plane::common::CommandType::SelfCheck;
}

bool TaskExecutionEngine::is_emergency_command_tree_locked() const {
    return !is_task_tree_ && (command_context_.type == plane::common::CommandType::StopMotor ||
                              command_context_.type == plane::common::CommandType::Disarm);
}

void TaskExecutionEngine::halt_tree_locked(bool restore_self_check) {
    const bool was_ticking = ticking_.exchange(false);
    // 飞控回执可能仍在等待，先取消目标需求并中断在途飞控异步等待，避免等待线程退出期间长时间阻塞。
    cancel_target_requirement();
    std::uint64_t exec_id = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        exec_id = execution_id_;
    }
    if (exec_id != 0) {
        flight_control_.cancel_execution(exec_id);
    }
    if (tick_thread_.joinable()) {
        tick_thread_.join();
    }
    // 此时 tick_thread_ 已退出，可先在锁外执行可能耗时 3 秒的自检恢复上锁。
    SelfCheckNode* self_check_to_restore = nullptr;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (tree_ready_ && restore_self_check && was_ticking && is_self_check_tree_locked() &&
            !tree_.subtrees.empty() && tree_.subtrees.front()) {
            for (const auto& node : tree_.subtrees.front()->nodes) {
                if (auto* self_check = dynamic_cast<SelfCheckNode*>(node.get())) {
                    self_check_to_restore = self_check;
                    break;
                }
            }
        }
    }
    if (self_check_to_restore != nullptr) {
        self_check_to_restore->restore_on_shutdown();
    }

    bool had_tree = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        had_tree = tree_ready_;
        if (tree_ready_) {
            tree_.haltTree();
        }
        tree_ready_ = false;
        current_node_.clear();
        geofence_.reset();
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
        const auto motion = flight_control_.own_motion_state();
        BT::NodeStatus status = BT::NodeStatus::IDLE;
        bool changed = false;
        bool exception_thrown = false;
        std::string exception_text;
        std::string result_detail;
        std::string geofence_detail;
        Geofence::EvalResult geofence_eval = Geofence::EvalResult::Ok;
        std::string node;
        ExecutionSnapshot snapshot;
        SelfCheckNode* self_check_on_exception = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!tree_ready_) {
                break;
            }
            snapshot.execution_id = execution_id_;
            snapshot.is_task_tree = is_task_tree_;
            snapshot.is_self_check = is_self_check_tree_locked();
            snapshot.is_emergency_command = is_emergency_command_tree_locked();
            snapshot.guidance_mode = active_guidance_mode_;
            snapshot.tree_name = current_tree_name_;
            snapshot.current_node = current_node_;
            geofence_eval = geofence_.evaluate(motion, geofence_detail);
            if (geofence_eval != Geofence::EvalResult::Breached) {
                try {
                    status = tree_.tickOnce();
                } catch (const std::exception& e) {
                    exception_thrown = true;
                    exception_text = e.what();
                    SPDLOG_ERROR("行为树执行抛出异常: currentBehaviorTree={} 原因={}", current_tree_name_,
                                 exception_text);
                }
                if (!tree_.subtrees.empty() && tree_.subtrees.front() && tree_.subtrees.front()->blackboard) {
                    const auto& blackboard = tree_.subtrees.front()->blackboard;
                    const bool has_node = blackboard->get("current_node", node);
                    if (has_node && !node.empty() && node != current_node_) {
                        current_node_ = node;
                        last_active_node_ = node;
                        changed = true;
                    }
                    if (exception_thrown && snapshot.is_self_check) {
                        for (const auto& bt_node : tree_.subtrees.front()->nodes) {
                            if (auto* self_check = dynamic_cast<SelfCheckNode*>(bt_node.get())) {
                                self_check_on_exception = self_check;
                                break;
                            }
                        }
                    } else if (!exception_thrown && snapshot.is_self_check &&
                               (status == BT::NodeStatus::SUCCESS || status == BT::NodeStatus::FAILURE)) {
                        if (!blackboard->get(SelfCheckNode::kResultDetail, result_detail)) {
                            status = BT::NodeStatus::FAILURE;
                            result_detail = "未获得自检结果详情，未确认恢复上锁";
                        }
                    } else if (!exception_thrown && status == BT::NodeStatus::FAILURE) {
                        static_cast<void>(blackboard->get(FlightActionNode::kFailureDetail, result_detail));
                    }
                }
                snapshot.current_node = current_node_;
            }
        }
        if (exception_thrown && self_check_on_exception != nullptr) {
            self_check_on_exception->restore_on_shutdown();
        }
        if (!ticking_) {
            return;
        }
        if (geofence_eval == Geofence::EvalResult::ReenteredSafeZone) {
            SPDLOG_INFO(
                "已回落至地理围栏安全高度内: geoPos.height={:.1f} geofence.max_height_m={:.1f}，恢复高度上限监控",
                motion.geoPos.height, config_.geofence_max_height_m);
        }
        if (geofence_eval == Geofence::EvalResult::Breached) {
            SPDLOG_WARN("{}", geofence_detail);
            finish(snapshot, plane::common::TaskStatus::Aborted, geofence_detail, /*geofence_triggered=*/true);
            return;
        }
        if (changed) publish_progress(snapshot, node);
        if (exception_thrown) {
            if (snapshot.is_self_check) {
                exception_text += "，已尝试恢复上锁";
            }
            finish(snapshot, plane::common::TaskStatus::Failed, "行为树异常: " + exception_text);
            return;
        }
        if (status == BT::NodeStatus::SUCCESS) {
            finish(snapshot, plane::common::TaskStatus::Completed, result_detail);
            return;
        }
        if (status == BT::NodeStatus::FAILURE) {
            finish(snapshot, plane::common::TaskStatus::Failed,
                   result_detail.empty() ? "节点执行失败: " + node : result_detail);
            return;
        }
        std::this_thread::sleep_for(interval);
    }
}

void TaskExecutionEngine::publish_progress(const ExecutionSnapshot& snapshot, const std::string& node) {
    if (snapshot.is_task_tree &&
        ((plane::core::anti_uav_uses_e2e(snapshot.guidance_mode) && node == "E2e") ||
         (plane::core::anti_uav_uses_onboard_terminal(snapshot.guidance_mode) && node == "OnboardTerminal"))) {
        // 进入视觉/端到端末制导阶段后允许雷达断更，不再输出 2 秒缺目标刷屏提示。
        cancel_target_requirement();
    }
    TaskProgress progress;
    progress.execution_id = snapshot.execution_id;
    progress.currentBehaviorTree = snapshot.tree_name;
    progress.currentNode = node;
    event_bus_.publish(events::kExecutionProgress, progress);
    SPDLOG_INFO("任务执行进度: currentBehaviorTree={} currentNode={}", snapshot.tree_name, node);
}

void TaskExecutionEngine::finish(const ExecutionSnapshot& snapshot, plane::common::TaskStatus status,
                                 const std::string& detail, bool geofence_triggered) {
    ticking_ = false;
    cancel_target_requirement();
    bool need_cleanup = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (tree_ready_) {
            tree_.haltTree();
            tree_ready_ = false;
        }
        current_node_.clear();
        geofence_.reset();
        need_cleanup = !control_cleaned_ && !snapshot.is_self_check && !snapshot.is_emergency_command;
        control_cleaned_ = true;
    }
    if (need_cleanup) {
        cleanup_control_for(snapshot.is_task_tree, snapshot.guidance_mode, snapshot.current_node,
                            /*hold_non_offboard_in_air=*/geofence_triggered, /*emergency=*/false);
    }
    // 若并发发生人工接管，end_control 返回 false，必须保留 execution_id_ 给后续 abort(true) 确认释放接管门禁。
    if (!flight_control_.end_control(snapshot.execution_id)) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (execution_id_ == snapshot.execution_id) {
            execution_id_ = 0;
            active_execution_id_.store(0, std::memory_order_release);
        }
    }
    TaskEngineResult result;
    result.execution_id = snapshot.execution_id;
    result.status = status;
    result.detail = detail;
    result.currentBehaviorTree = snapshot.tree_name;
    result.currentNode = snapshot.current_node;
    result.geofence_triggered = geofence_triggered;
    event_bus_.publish(events::kEngineResult, result);
    SPDLOG_INFO("行为树结束: currentBehaviorTree={} status={} detail={}", snapshot.tree_name,
                std::string(magic_enum::enum_name(status)), detail);
}

void TaskExecutionEngine::cleanup_control_for(bool is_task_tree, plane::core::AntiUavGuidanceMode guidance_mode,
                                              const std::string& last_node, bool hold_non_offboard_in_air,
                                              bool emergency) {
    if (emergency || cleanup_aborted_.load(std::memory_order_acquire)) {
        if (is_task_tree && !plane::core::anti_uav_uses_e2e(guidance_mode) &&
            !plane::core::anti_uav_uses_onboard_terminal(guidance_mode)) {
            std::string stop_error;
            if (!flight_control_.stop_terminal_guidance(stop_error) && !stop_error.empty()) {
                SPDLOG_WARN("紧急抢占发送单次末制导 Stop 失败: {}", stop_error);
            }
        }
        midcourse_controller_.stop();
        onboard_terminal_controller_.stop();
        e2e_controller_.stop(/*flush_log=*/false);
        if (is_task_tree) {
            camera_control_.set_task_auto_lock_enabled(false);
        }
        flight_control_.discard_offboard_state();
        SPDLOG_WARN("紧急指令第一优先级抢占：跳过慢清理与 Hold，立即释放控制权");
        return;
    }

    auto hold_if_non_offboard_in_air = [&]() {
        if (!hold_non_offboard_in_air || !flight_control_.control_can_advance() ||
            cleanup_aborted_.load(std::memory_order_acquire)) {
            return;
        }
        const auto status = flight_control_.flight_status();
        const bool airborne_or_taking_off = status.in_air || status.flight_mode == "Takeoff";
        if (!status.connected || !airborne_or_taking_off || status.flight_mode == "Offboard" ||
            status.flight_mode == "Hold") {
            return;
        }
        std::string hold_error;
        if (!flight_control_.hold_on_cleanup(hold_error)) {
            SPDLOG_WARN("中止非 Offboard 空中动作后切入 Hold 失败: flight_mode={} 原因={}", status.flight_mode,
                        hold_error);
        }
    };

    if (is_task_tree && plane::core::anti_uav_uses_e2e(guidance_mode)) {
        if (guidance_mode == plane::core::AntiUavGuidanceMode::MidcourseE2e) {
            midcourse_controller_.stop();
        }
        e2e_controller_.stop(/*flush_log=*/false);
        camera_control_.set_task_auto_lock_enabled(false);
        flight_control_.clear_offboard();
        hold_if_non_offboard_in_air();
        if (!cleanup_aborted_.load(std::memory_order_acquire)) {
            e2e_controller_.flush_deferred_logs();
        }
        return;
    }
    if (is_task_tree && plane::core::anti_uav_uses_onboard_terminal(guidance_mode)) {
        midcourse_controller_.stop();
        onboard_terminal_controller_.stop();
        camera_control_.set_task_auto_lock_enabled(false);
        flight_control_.clear_offboard();
        hold_if_non_offboard_in_air();
        return;
    }
    if (is_task_tree) {
        const auto status_before_stop = flight_control_.terminal_guidance_status();
        const bool px4_terminal_reported_active =
            status_before_stop &&
            status_before_stop->state != plane::flight_control::TerminalGuidanceState::NotStarted;
        const bool px4_terminal_may_be_active =
            px4_terminal_reported_active || last_node == "TerminalGuidance" || flight_control_.is_offboard_handed_over();

        std::string stop_error;
        const bool stop_confirmed =
            stop_px4_terminal_and_wait(/*abort_on_interruption=*/false, px4_terminal_may_be_active, stop_error);
        camera_control_.set_task_auto_lock_enabled(false);
        midcourse_controller_.stop();
        if (cleanup_aborted_.load(std::memory_order_acquire)) {
            flight_control_.discard_offboard_state();
            return;
        }
        if (stop_confirmed) {
            flight_control_.clear_offboard();
            hold_if_non_offboard_in_air();
        } else {
            SPDLOG_ERROR("末制导 Stop 确认未完成，禁止向飞控强切 Hold: {}", stop_error);
            flight_control_.discard_offboard_state();
        }
        return;
    }
    midcourse_controller_.stop();
    onboard_terminal_controller_.stop();
    e2e_controller_.stop();
    flight_control_.clear_offboard();
    hold_if_non_offboard_in_air();
}

bool TaskExecutionEngine::stop_px4_terminal_and_wait(bool abort_on_interruption, bool px4_terminal_may_be_active,
                                                     std::string& error) {
    constexpr int kStopRetryCount = 3;
    constexpr auto kStopRetryInterval = std::chrono::milliseconds(50);
    constexpr int kNotStartedShortWindowMs = 200;

    const auto status_before_stop = flight_control_.terminal_guidance_status();
    const bool initial_state_was_not_started =
        status_before_stop &&
        status_before_stop->state == plane::flight_control::TerminalGuidanceState::NotStarted;
    const bool initial_state_was_failed =
        status_before_stop && status_before_stop->state == plane::flight_control::TerminalGuidanceState::Failed;

    int stop_send_attempts = 0;
    std::optional<std::chrono::steady_clock::time_point> stop_sent_at;
    auto send_stop_once = [&](bool first) {
        std::string send_error;
        ++stop_send_attempts;
        if (flight_control_.stop_terminal_guidance(send_error)) {
            if (!stop_sent_at) {
                stop_sent_at = std::chrono::steady_clock::now();
            }
            if (first) {
                SPDLOG_INFO("末制导 Stop 已下发，等待飞控复位至 NotStarted");
            }
        } else if (first && !send_error.empty()) {
            SPDLOG_WARN("末制导 Stop 首次下发失败: {}", send_error);
        }
    };

    send_stop_once(/*first=*/true);

    if (cleanup_aborted_.load(std::memory_order_acquire)) {
        error = "末制导 Stop 等待被紧急指令打断";
        return false;
    }

    // 未进入末制导且飞控从未上报末制导状态时，尽力发一次 Stop 即可结束清理，不阻塞 4 s。
    if (!px4_terminal_may_be_active && !status_before_stop) {
        return true;
    }

    const auto start_wait = std::chrono::steady_clock::now();
    const auto long_deadline = start_wait + std::chrono::milliseconds(config_.px4_terminal_stop_timeout_ms);
    const int short_window_ms = std::min(config_.px4_terminal_stop_timeout_ms, kNotStartedShortWindowMs);
    const auto short_deadline = start_wait + std::chrono::milliseconds(short_window_ms);
    bool saw_non_not_started_after_stop = false;
    bool failed_retry_armed = false;
    int failed_retry_attempts = 0;

    while (true) {
        if (cleanup_aborted_.load(std::memory_order_acquire)) {
            error = "末制导 Stop 等待被紧急指令打断";
            SPDLOG_WARN("{}", error);
            return false;
        }
        if (abort_on_interruption && (!ticking_.load() || !flight_control_.control_can_advance())) {
            error = "任务已中止或触发人工接管";
            return false;
        }
        const auto status = flight_control_.terminal_guidance_status();
        if (stop_sent_at && status && status->received_at >= *stop_sent_at &&
            status->state != plane::flight_control::TerminalGuidanceState::NotStarted) {
            saw_non_not_started_after_stop = true;
            if (!initial_state_was_failed && !failed_retry_armed &&
                status->state == plane::flight_control::TerminalGuidanceState::Failed) {
                failed_retry_armed = true;
                ++failed_retry_attempts;
                SPDLOG_INFO("等待末制导复位期间观测到 state=Failed，补发 TUNNEL Stop 促使飞控复位至 NotStarted");
                send_stop_once(/*first=*/false);
            }
        }
        if (stop_sent_at && plane::flight_control::terminal_guidance_stop_confirmed(
                                status, *stop_sent_at, initial_state_was_not_started,
                                saw_non_not_started_after_stop)) {
            SPDLOG_INFO("末制导清理完成: state=NotStarted stop_send_attempts={}", stop_send_attempts);
            return true;
        }
        const auto active_deadline =
            (initial_state_was_not_started && !saw_non_not_started_after_stop) ? short_deadline : long_deadline;
        const auto now = std::chrono::steady_clock::now();
        if (!flight_control_.flight_status().connected && stop_send_attempts >= kStopRetryCount) {
            break;
        }
        if (now >= active_deadline && (stop_send_attempts >= kStopRetryCount || now >= long_deadline)) {
            break;
        }
        const auto next_wake = std::min(active_deadline, now + kStopRetryInterval);
        if (next_wake > now) {
            std::unique_lock<std::mutex> wait_lock(cleanup_wait_mutex_);
            cleanup_wait_cv_.wait_until(wait_lock, next_wake,
                                        [this]() { return cleanup_aborted_.load(std::memory_order_acquire); });
            if (cleanup_aborted_.load(std::memory_order_acquire)) {
                error = "末制导 Stop 等待被紧急指令打断";
                SPDLOG_WARN("{}", error);
                return false;
            }
        }
        if (stop_send_attempts < kStopRetryCount) {
            send_stop_once(/*first=*/false);
        } else if (failed_retry_armed && failed_retry_attempts < kStopRetryCount) {
            ++failed_retry_attempts;
            send_stop_once(/*first=*/false);
        }
    }
    if (initial_state_was_not_started && !saw_non_not_started_after_stop &&
        (stop_sent_at || !px4_terminal_may_be_active)) {
        SPDLOG_INFO("末制导 Stop 短清理窗口完成且未进入打击状态: stop_send_attempts={} window_ms={}",
                    stop_send_attempts, short_window_ms);
        return true;
    }
    error = "飞控末制导 Stop 复位确认超时（stop_timeout_ms=" + std::to_string(config_.px4_terminal_stop_timeout_ms) +
            " stop_send_attempts=" + std::to_string(stop_send_attempts) + "）";
    SPDLOG_WARN("{}", error);
    return false;
}

bool TaskExecutionEngine::prepare_reattack_to_following(std::string& error) {
    if (!ticking_.load() || !flight_control_.control_can_advance()) {
        error = "任务已中止或触发人工接管";
        return false;
    }
    const auto flight_status = flight_control_.flight_status();
    if (!flight_status.connected) {
        error = "飞控未连接";
        return false;
    }

    if (active_guidance_mode_ == plane::core::AntiUavGuidanceMode::MidcoursePx4Terminal) {
        if (!stop_px4_terminal_and_wait(/*abort_on_interruption=*/true, /*px4_terminal_may_be_active=*/true, error)) {
            return false;
        }
        const auto motion = flight_control_.own_motion_state();
        plane::common::NedVelocity hold_vel{};
        if (std::isfinite(motion.vn_m_s) && std::isfinite(motion.ve_m_s) && std::isfinite(motion.vd_m_s)) {
            hold_vel.north_m_s = motion.vn_m_s;
            hold_vel.east_m_s = motion.ve_m_s;
            hold_vel.down_m_s = motion.vd_m_s;
        }
        if (std::isfinite(motion.yaw_deg)) {
            hold_vel.yaw_deg = motion.yaw_deg;
        }
        std::string fc_error;
        if (!flight_control_.set_ned_velocity(hold_vel, fc_error)) {
            error = "恢复机载 Offboard 速度保活失败: " + fc_error;
            return false;
        }
    } else if (active_guidance_mode_ == plane::core::AntiUavGuidanceMode::MidcourseE2e) {
        e2e_controller_.stop();
        if (!ticking_.load() || !flight_control_.control_can_advance()) {
            error = "E2E 会话停止期间任务已中止或触发人工接管";
            return false;
        }
        restore_target_requirement(task_context_.targetTrackId);
    } else if (active_guidance_mode_ == plane::core::AntiUavGuidanceMode::MidcourseOnboardTerminal) {
        onboard_terminal_controller_.stop();
        if (!ticking_.load() || !flight_control_.control_can_advance()) {
            error = "机载末制导停止期间任务已中止或触发人工接管";
            return false;
        }
        restore_target_requirement(task_context_.targetTrackId);
    } else {
        error = "当前制导分支不支持二次尾追";
        return false;
    }

    // 取消首轮自动锁定与残余光学跟踪，防止掉头绕飞期间误锁杂波阻塞两轴云台引导。
    camera_control_.set_task_auto_lock_enabled(false);
    midcourse_controller_.stop();
    return true;
}

void TaskExecutionEngine::cancel_target_requirement() {
    // Runtime 已停止模块后可先析构目标管理；已取消的需求不再访问该依赖。
    if (target_requirement_active_.exchange(false)) {
        target_store_.set_required_gcs_target(std::nullopt);
    }
}

void TaskExecutionEngine::restore_target_requirement(const std::string& track_id) {
    target_requirement_active_.store(true);
    target_store_.set_required_gcs_target(track_id);
}

}  // namespace plane::task
