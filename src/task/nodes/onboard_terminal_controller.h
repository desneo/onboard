#pragma once

#include <memory>
#include <string>

#include "algorithm/terminal_alg.h"
#include "camera/camera_control_api.h"
#include "core/config.h"
#include "flight_control/flight_control_api.h"

namespace plane::task {

/// 机载末制导控制器：封装 libterminal_alg.so 生命周期、50 Hz 独立控制循环、
/// 中制导期间后台 ready 监测、交班零跳变接管与安全超时/失锁退出保护。
class OnboardTerminalController {
   public:
    enum class Status { Running, Failure };

    OnboardTerminalController(const plane::core::AppConfig& config,
                              plane::flight_control::FlightControlApi& flight_control,
                              plane::camera::CameraControlApi& camera_control);
    ~OnboardTerminalController();

    /// 在中制导阶段启动后台 50 Hz 就绪监测（处于 NotStarted，不下发飞控或云台指令）。
    bool begin_standby(std::string& error);
    /// 交班进入 OnboardTerminal 节点时调用：在 50 Hz 线程内原子下发 Start 切入 Striking 并接管加速度输出。
    bool activate(std::string& error);
    /// 读取最新算法状态快照（state / ready / fail），供中制导判定交班条件。
    plane::algorithm::TerminalStatus latest_status() const;
    /// 轮询控制器运行状态（Running / Failure）。
    Status poll(std::string& error);
    /// 停止 50 Hz 控制线程并向算法发送 Stop 复位状态机（幂等）。
    void stop();

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace plane::task
