#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "model/message.h"

namespace plane::task {

/// 任务执行引擎接口；M5 实现（ARCHITECTURE §8/§9）。
class TaskExecutionEngineApi {
   public:
    enum class AbortMode {
        Normal,            ///< 常规独立指令替换：清理 Offboard，不额外对非 Offboard 切 Hold
        HoldNonOffboard,   ///< TaskInfo(Stop) 或新任务替换：清理 Offboard，空中非 Offboard/Hold 态主动切 Hold
        RcSmoothTakeover,  ///< 遥控器 CH7 (1→0) 安全平滑接管：Offboard 走缓减速/px4_terminal 等内部平滑切 Hold，非 Offboard 空中切 Hold，自检恢复上锁
        Takeover,          ///< 飞行模式开关硬接管确认中止：保留飞控实际模式，严禁发 Hold
        Emergency,         ///< StopMotor/Disarm 第一优先级抢占：零等待跳过慢清理并强制解除旧门控
    };

    virtual ~TaskExecutionEngineApi() = default;

    /// 校验任务启动前是否满足地理围栏限制；返回 false 表示拒绝并通过 reason 返回中文原因。
    virtual bool allow_task_start(const plane::common::TaskInfo&, std::string& reason) const {
        reason.clear();
        return true;
    }

    /// 校验指令启动前是否满足地理围栏限制；返回 false 表示拒绝并通过 reason 返回中文原因。
    virtual bool allow_command_start(const plane::common::Command&, std::string& reason) const {
        reason.clear();
        return true;
    }

    /// 返回当前已接受 GCS 目标的全局版本快照；未接入目标存储的替身返回 nullopt。
    virtual std::optional<std::uint64_t> snapshot_target_revision() const { return std::nullopt; }

    virtual bool start(std::uint64_t execution_id, const plane::common::TaskInfo& task, std::string& error) = 0;

    /// 以任务入队瞬间快照的目标版本启动任务（默认转发至 start）。
    virtual bool start_with_target_revision(std::uint64_t execution_id, const plane::common::TaskInfo& task,
                                            std::optional<std::uint64_t>, std::string& error) {
        return start(execution_id, task, error);
    }

    /// 启动基础指令行为树；成功表示指令已被接受并开始执行。
    virtual bool start_command(std::uint64_t execution_id, const plane::common::Command& command,
                               std::string& error) = 0;

    /// 已进入接管时，正常中止保留该次执行，等待调度器处理接管结果。
    virtual bool abort(bool acknowledge_takeover = false) = 0;
    /// 按指定中止模式清理现行执行（默认兼容转发至 abort(bool)）。
    virtual bool abort_with_mode(AbortMode mode) {
        return abort(mode == AbortMode::Takeover || mode == AbortMode::Emergency);
    }
    /// 紧急指令（StopMotor/Disarm）无锁即时打断在途退出清理（高速缓减速、末制导 Stop 等待与异步飞控 RPC）。
    virtual void cancel_cleanup() {}
    virtual bool control_can_advance() const = 0;
};

}  // namespace plane::task
