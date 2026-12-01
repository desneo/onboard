#pragma once

#include <memory>
#include <string>
#include <string_view>

#include "camera/pod_transport.h"

namespace plane::camera {

/// 导引头状态原始帧的输出端点。实现必须保持单帧字节顺序不变。
class PodFrameSink {
   public:
    virtual ~PodFrameSink() = default;

    virtual bool open(std::string& error) = 0;
    virtual bool send(const PodFrame& frame, std::string& error) = 0;
    virtual void close() = 0;
};

/// 异步转发有效导引头状态帧，不参与吊舱控制链路的成败判定。
class PodFrameForwarder {
   public:
    virtual ~PodFrameForwarder() = default;

    virtual void start() = 0;
    virtual void submit(const PodFrame& frame) = 0;
    virtual void stop() = 0;
};

/// 支持 udp://<主机>:<端口> 和 serial:///dev/<设备>:<波特率>。
std::unique_ptr<PodFrameForwarder> make_pod_frame_forwarder(std::string_view url, std::string& error);

/// 注入输出端点，供内部测试和后续硬件端点复用。
std::unique_ptr<PodFrameForwarder> make_pod_frame_forwarder(std::unique_ptr<PodFrameSink> sink,
                                                            std::string destination);

}  // namespace plane::camera
