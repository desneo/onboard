#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "camera/camera_control_api.h"
#include "core/config.h"
#include "flight_control/flight_control_api.h"
#include "state/state_store_api.h"
#include "target/target_store_api.h"

namespace plane::task {

/// 端到端反无制导控制器：封装 libe2e_alg.so 生命周期、60 Hz 独立控制循环、
/// 水平距离自动跟踪触发、双轴预锁凝视交权与最长运行超时保护。
class E2eController {
   public:
    enum class Status { Running, Failure };

    E2eController(const plane::core::AppConfig& config, plane::flight_control::FlightControlApi& flight_control,
                  plane::state::StateStoreApi& state_store, plane::target::TargetStoreApi& target_store,
                  plane::camera::CameraControlApi& camera_control);
    ~E2eController();

    bool begin(const std::string& target_track_id, std::uint64_t target_revision, std::string& error);
    /// 在中制导期间启动后台 60 Hz 静默预热会话（仅演进算法隐状态与消旋缓冲，不下发飞控或云台指令）。
    bool begin_prewarm(const std::string& target_track_id, std::uint64_t target_revision, std::string& error);
    /// 交班或独立进入 E2e 节点时调用：若已有预热会话则无缝激活为 Active，否则按独立模式新建会话。
    /// @param reattack_fallback_armed 为 true 时表示当前处于迎头首轮且允许失败转二次尾追：
    ///        发生越点改平（PassAbortLatched）、光学失锁超时或末端超时时将标记为可重攻失败并保持 Offboard 速度保活。
    bool activate_or_begin(const std::string& target_track_id, std::uint64_t target_revision, std::string& error,
                           bool reattack_fallback_armed = false, bool* retryable_out = nullptr);
    /// 查询后台预热会话是否健康且已满 warmup_duration_ms。
    bool prewarm_ready(std::int64_t* elapsed_ms_out = nullptr) const;
    /// 交班前将中制导已触发的导引头自动锁定状态移交给预热会话。
    void handoff_auto_lock(bool auto_lock_requested);
    Status poll(std::string& error, bool* retryable_out = nullptr);
    /// 停止 E2E 会话；flush_log=false 跳过同步 fsync 刷盘（供高速缓减速前无缝衔接与急停抢占使用，延迟至安全悬停后或析构落盘）。
    void stop(bool flush_log = true);
    /// 将此前因缓减速或急停抢占延迟落盘的 E2E 黑匣子日志刷盘。
    void flush_deferred_logs();

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace plane::task
