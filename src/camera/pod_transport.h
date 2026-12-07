#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace plane::camera {

using PodFrame = std::vector<std::uint8_t>;

/// 传输层负责收发候选帧或字节块，型号驱动负责帧同步、校验与业务解码。
class PodTransport {
   public:
    using Clock = std::chrono::steady_clock;

    virtual ~PodTransport() = default;

    /// 是否为字节流传输（如 TCP、串口）；字节流模式下由驱动完成拆帧、粘包与坏字节重同步。
    virtual bool is_stream() const { return false; }
    virtual bool start(std::string& error) = 0;
    /// 推进非阻塞建连或断线重连状态机（无独立 I/O 线程的假传输可按需使用）。
    virtual void poll(Clock::time_point /*now*/) {}
    /// 消费流重置标记（如 TCP 断开或重连后清空协议拆帧缓存）。
    virtual bool consume_stream_reset() { return false; }
    /// 上层遥测超时通知，供流式传输回收僵死连接并重连。
    virtual void on_telemetry_timeout(Clock::time_point /*now*/) {}
    virtual bool send(const PodFrame& frame, std::string& error) = 0;
    /// 非阻塞读取，没有待处理数据或帧时返回 false。
    virtual bool receive(PodFrame& frame) = 0;
    /// 注册收到新遥测数据时的异步唤醒回调（在传输层 I/O 线程中触发，须保持轻量）。
    virtual void set_rx_notify(std::function<void()> /*callback*/) {}
    virtual void stop() = 0;
};

std::unique_ptr<PodTransport> make_pod_transport(std::string_view url, std::string_view local_ip, std::string& error);

}  // namespace plane::camera
