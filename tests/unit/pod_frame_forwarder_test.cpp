#include "camera/pod_frame_forwarder.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;
using plane::camera::make_pod_frame_forwarder;
using plane::camera::PodFrame;
using plane::camera::PodFrameSink;

void require(bool condition, const char* detail) {
    if (!condition) {
        std::cerr << detail << '\n';
        std::exit(1);
    }
}

class FakeSink final : public PodFrameSink {
   public:
    bool open(std::string& error) override {
        std::lock_guard<std::mutex> lock(mutex_);
        ++open_calls_;
        (void)error;
        changed_.notify_all();
        return true;
    }

    bool send(const PodFrame& frame, std::string& error) override {
        std::unique_lock<std::mutex> lock(mutex_);
        attempted_.push_back(frame);
        changed_.notify_all();
        changed_.wait(lock, [this]() { return !block_send_; });
        if (failed_sends_ > 0) {
            --failed_sends_;
            error = "模拟发送失败";
            changed_.notify_all();
            return false;
        }
        sent_.push_back(frame);
        changed_.notify_all();
        return true;
    }

    void close() override {
        std::lock_guard<std::mutex> lock(mutex_);
        ++close_calls_;
        changed_.notify_all();
    }

    void set_block_send(bool block) {
        std::lock_guard<std::mutex> lock(mutex_);
        block_send_ = block;
        changed_.notify_all();
    }

    void fail_sends(int count) {
        std::lock_guard<std::mutex> lock(mutex_);
        failed_sends_ = count;
    }

    bool wait_for(const std::function<bool(const FakeSink&)>& predicate, std::chrono::milliseconds timeout = 2500ms) {
        std::unique_lock<std::mutex> lock(mutex_);
        return changed_.wait_for(lock, timeout, [this, &predicate]() { return predicate(*this); });
    }

    int open_calls() const { return open_calls_; }
    int close_calls() const { return close_calls_; }
    const std::vector<PodFrame>& attempted() const { return attempted_; }
    const std::vector<PodFrame>& sent() const { return sent_; }
    std::vector<PodFrame> attempted_snapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return attempted_;
    }
    std::vector<PodFrame> sent_snapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return sent_;
    }

   private:
    mutable std::mutex mutex_;
    std::condition_variable changed_;
    bool block_send_ = false;
    int failed_sends_ = 0;
    int open_calls_ = 0;
    int close_calls_ = 0;
    std::vector<PodFrame> attempted_;
    std::vector<PodFrame> sent_;
};

void test_queue_drops_oldest_frame() {
    auto sink = std::make_unique<FakeSink>();
    auto* observed = sink.get();
    auto forwarder = make_pod_frame_forwarder(std::move(sink), "fake://queue");
    observed->set_block_send(true);
    forwarder->start();
    require(observed->wait_for([](const FakeSink& value) { return value.open_calls() == 1; }),
            "转发器未打开测试端点");

    forwarder->submit({0});
    require(observed->wait_for([](const FakeSink& value) { return value.attempted().size() == 1; }),
            "首帧未进入发送端点");
    for (int value = 1; value <= 130; ++value) {
        forwarder->submit({static_cast<std::uint8_t>(value)});
    }
    observed->set_block_send(false);
    require(observed->wait_for([](const FakeSink& value) { return value.sent().size() == 129; }),
            "拥塞解除后未发送保留帧");
    const auto sent = observed->sent_snapshot();
    require(sent.front() == PodFrame{0} && sent[1] == PodFrame{3} && sent.back() == PodFrame{130},
            "128 帧队列未丢弃最旧帧");
    forwarder->stop();
}

void test_failure_clears_queue_and_retries() {
    auto sink = std::make_unique<FakeSink>();
    auto* observed = sink.get();
    sink->fail_sends(1);
    sink->set_block_send(true);
    auto forwarder = make_pod_frame_forwarder(std::move(sink), "fake://retry");
    forwarder->start();
    require(observed->wait_for([](const FakeSink& value) { return value.open_calls() == 1; }),
            "转发器未打开失败测试端点");

    forwarder->submit({1});
    require(observed->wait_for([](const FakeSink& value) { return value.attempted().size() == 1; }),
            "失败测试首帧未进入发送端点");
    forwarder->submit({2});
    forwarder->submit({3});
    observed->set_block_send(false);
    require(observed->wait_for([](const FakeSink& value) { return value.close_calls() >= 1; }),
            "发送失败后未关闭端点");
    forwarder->submit({4});
    std::this_thread::sleep_for(200ms);
    require(observed->attempted_snapshot().size() == 1, "转发端点未等待一秒便重试");
    require(observed->wait_for([](const FakeSink& value) {
                return value.open_calls() >= 2 && value.sent().size() == 1;
            }),
            "转发端点一秒后未重连发送");
    require(observed->attempted_snapshot() == std::vector<PodFrame>({PodFrame{1}, PodFrame{4}}) &&
                observed->sent_snapshot() == std::vector<PodFrame>({PodFrame{4}}),
            "发送失败后未清空旧队列或丢失重试期间的新帧");
    forwarder->stop();
}

class UdpReceiver {
   public:
    explicit UdpReceiver(in_addr local_address) : fd_(::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)) {
        require(fd_ >= 0, "创建 UDP 测试 socket 失败");
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr = local_address;
        require(::bind(fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0,
                "绑定 UDP 测试 socket 失败");
        socklen_t size = sizeof(address);
        require(::getsockname(fd_, reinterpret_cast<sockaddr*>(&address), &size) == 0, "读取 UDP 测试端口失败");
        port_ = ntohs(address.sin_port);
    }
    ~UdpReceiver() { ::close(fd_); }

    unsigned port() const { return port_; }

    PodFrame receive() const {
        pollfd readable{fd_, POLLIN, 0};
        require(::poll(&readable, 1, 2000) == 1, "等待 UDP 转发帧超时");
        std::uint8_t buffer[256];
        const auto size = ::recv(fd_, buffer, sizeof(buffer), 0);
        require(size >= 0, "读取 UDP 转发帧失败");
        return PodFrame(buffer, buffer + size);
    }

   private:
    int fd_ = -1;
    unsigned port_ = 0;
};

struct LocalIpv4 {
    in_addr address{};
    std::string text;
};

LocalIpv4 local_ipv4() {
    ifaddrs* interfaces = nullptr;
    require(::getifaddrs(&interfaces) == 0, "无法枚举转发测试机 IPv4 地址");
    LocalIpv4 result;
    for (const auto* entry = interfaces; entry != nullptr; entry = entry->ifa_next) {
        if (entry->ifa_addr == nullptr || entry->ifa_addr->sa_family != AF_INET ||
            (entry->ifa_flags & IFF_UP) == 0 || (entry->ifa_flags & IFF_LOOPBACK) != 0) {
            continue;
        }
        result.address = reinterpret_cast<const sockaddr_in*>(entry->ifa_addr)->sin_addr;
        char buffer[INET_ADDRSTRLEN];
        if (::inet_ntop(AF_INET, &result.address, buffer, sizeof(buffer)) != nullptr) {
            result.text = buffer;
            break;
        }
    }
    ::freeifaddrs(interfaces);
    require(!result.text.empty(), "转发测试机没有可用的非回环 IPv4 地址");
    return result;
}

void test_udp_preserves_datagram_boundaries() {
    const auto local = local_ipv4();
    UdpReceiver receiver(local.address);
    std::string error;
    auto forwarder = make_pod_frame_forwarder(
        "udp://" + local.text + ":" + std::to_string(receiver.port()), error);
    require(forwarder != nullptr, "创建 UDP 状态帧转发器失败");
    forwarder->start();
    forwarder->submit({0x11, 0x12});
    forwarder->submit({0x21, 0x22, 0x23});
    require(receiver.receive() == PodFrame({0x11, 0x12}) &&
                receiver.receive() == PodFrame({0x21, 0x22, 0x23}),
            "UDP 转发未保持一帧一个数据报");
    forwarder->stop();
}

void test_serial_writes_raw_frame() {
    const int master = ::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
    require(master >= 0 && ::grantpt(master) == 0 && ::unlockpt(master) == 0, "创建串口伪终端失败");
    const char* device = ::ptsname(master);
    require(device != nullptr, "读取串口伪终端路径失败");

    std::string error;
    auto forwarder = make_pod_frame_forwarder("serial://" + std::string(device) + ":115200", error);
    require(forwarder != nullptr, "创建串口状态帧转发器失败");
    forwarder->start();
    const PodFrame expected{0x55, 0xAA, 0x03, 0x00};
    forwarder->submit(expected);
    pollfd readable{master, POLLIN, 0};
    require(::poll(&readable, 1, 2000) == 1, "等待串口转发帧超时");
    std::uint8_t buffer[32];
    const auto size = ::read(master, buffer, sizeof(buffer));
    require(size == static_cast<ssize_t>(expected.size()) && PodFrame(buffer, buffer + size) == expected,
            "串口未原样写入状态帧");
    const int slave = ::open(device, O_RDWR | O_NOCTTY | O_CLOEXEC);
    termios options{};
    require(slave >= 0 && ::tcgetattr(slave, &options) == 0, "读取转发串口实际参数失败");
    bool no_flow_control = (options.c_iflag & (IXON | IXOFF | IXANY)) == 0;
#ifdef CRTSCTS
    no_flow_control = no_flow_control && (options.c_cflag & CRTSCTS) == 0;
#endif
    require((options.c_cflag & CSIZE) == CS8 && (options.c_cflag & (PARENB | CSTOPB)) == 0 &&
                no_flow_control && (options.c_lflag & (ICANON | ECHO)) == 0 &&
                (options.c_oflag & OPOST) == 0 && ::cfgetospeed(&options) == B115200,
            "转发串口未配置为 raw 8N1 或仍启用流控");
    ::close(slave);
    forwarder->stop();
    ::close(master);
}

void test_invalid_urls_are_rejected() {
    std::string error;
    require(!make_pod_frame_forwarder("tcp://127.0.0.1:8001", error) &&
                !make_pod_frame_forwarder("udp://:8001", error) &&
                !make_pod_frame_forwarder("udp://localhost:8001", error) &&
                !make_pod_frame_forwarder("udp://127.0.0.1:8001", error) &&
                !make_pod_frame_forwarder("serial:///dev/ttyS0:12345", error),
            "接受了无效的状态帧转发地址");
}

}  // namespace

int main() {
    test_queue_drops_oldest_frame();
    test_failure_clears_queue_and_retries();
    test_udp_preserves_datagram_boundaries();
    test_serial_writes_raw_frame();
    test_invalid_urls_are_rejected();
    return 0;
}
