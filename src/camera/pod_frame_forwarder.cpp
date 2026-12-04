#include "camera/pod_frame_forwarder.h"

#include <asio/ip/udp.hpp>
#include <asio/serial_port.hpp>
#include <asio/steady_timer.hpp>
#include <spdlog/spdlog.h>

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include "camera/asio_io_utils.h"

namespace plane::camera {
namespace {

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

constexpr std::size_t kQueueLimit = 128;
constexpr auto kRetryPeriod = 1s;
constexpr auto kFailureLogPeriod = 5s;
constexpr auto kSerialWriteTimeout = 500ms;

class UdpFrameSink final : public PodFrameSink {
   public:
    UdpFrameSink(std::string host, std::string port) : host_(std::move(host)), port_(std::move(port)) {}
    ~UdpFrameSink() override { close(); }

    bool open(std::string& error) override {
        return detail::open_connected_udp(io_, socket_, host_, port_, std::nullopt, {}, /*numeric_host_only=*/true,
                                          "转发 UDP ", error);
    }

    bool send(const PodFrame& frame, std::string& error) override {
        asio::error_code ec;
        const std::size_t sent = socket_.send(asio::buffer(frame), 0, ec);
        if (ec) {
            error = "转发 UDP 状态帧失败：" + ec.message();
            return false;
        }
        if (sent != frame.size()) {
            error = "转发 UDP 状态帧未完整发送";
            return false;
        }
        return true;
    }

    void close() override {
        if (socket_.is_open()) {
            asio::error_code ignored;
            socket_.close(ignored);
        }
    }

   private:
    std::string host_;
    std::string port_;
    asio::io_context io_;
    asio::ip::udp::socket socket_{io_};
};

class SerialFrameSink final : public PodFrameSink {
   public:
    SerialFrameSink(std::string device, unsigned baud) : device_(std::move(device)), baud_(baud) {}
    ~SerialFrameSink() override { close(); }

    bool open(std::string& error) override {
        return detail::open_serial_raw_8n1(port_, device_, baud_, "转发串口", error);
    }

    bool send(const PodFrame& frame, std::string& error) override {
        bool timed_out = false;
        asio::error_code write_ec;
        if (detail::write_all_with_timeout(io_, port_, write_timer_, frame, kSerialWriteTimeout, timed_out, write_ec)) {
            return true;
        }
        error = timed_out ? std::string("写入转发串口超时") : ("写入转发串口失败：" + write_ec.message());
        return false;
    }

    void close() override {
        write_timer_.cancel();
        if (port_.is_open()) {
            asio::error_code ignored;
            port_.close(ignored);
        }
    }

   private:
    std::string device_;
    unsigned baud_ = 0;
    // io_ 必须先于依赖它的 port_ 与 write_timer_ 声明，保证析构顺序安全。
    asio::io_context io_;
    asio::serial_port port_{io_};
    asio::steady_timer write_timer_{io_};
};

class AsyncPodFrameForwarder final : public PodFrameForwarder {
   public:
    AsyncPodFrameForwarder(std::unique_ptr<PodFrameSink> sink, std::string destination)
        : sink_(std::move(sink)), destination_(std::move(destination)) {}
    ~AsyncPodFrameForwarder() override { stop(); }

    void start() override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (running_) {
            return;
        }
        running_ = true;
        worker_ = std::thread(&AsyncPodFrameForwarder::worker_loop, this);
    }

    void submit(const PodFrame& frame) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!running_) {
            return;
        }
        if (queue_.size() == kQueueLimit) {
            queue_.pop_front();
            ++dropped_since_log_;
            const auto now = Clock::now();
            if (now >= next_queue_log_) {
                SPDLOG_WARN("导引头状态报文转发队列拥塞: pod_status_forward_url={}，累计丢弃 {} 帧",
                            destination_, dropped_since_log_);
                dropped_since_log_ = 0;
                next_queue_log_ = now + kFailureLogPeriod;
            }
        }
        queue_.push_back(frame);
        wake_.notify_one();
    }

    void stop() override {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!running_) {
                return;
            }
            running_ = false;
            queue_.clear();
        }
        wake_.notify_one();
        if (worker_.joinable()) {
            worker_.join();
        }
    }

   private:
    void clear_queue() {
        std::lock_guard<std::mutex> lock(mutex_);
        queue_.clear();
    }

    void report_failure(const std::string& error, Clock::time_point now) {
        if (error != last_error_ || now >= next_failure_log_) {
            SPDLOG_WARN("导引头状态报文转发失败: pod_status_forward_url={}，{}", destination_, error);
            last_error_ = error;
            next_failure_log_ = now + kFailureLogPeriod;
        }
    }

    void worker_loop() {
        bool opened = false;
        auto next_open = Clock::time_point::min();
        while (true) {
            if (!opened) {
                std::unique_lock<std::mutex> lock(mutex_);
                if (!running_) {
                    break;
                }
                if (Clock::now() < next_open) {
                    wake_.wait_until(lock, next_open, [this]() { return !running_; });
                    if (!running_) {
                        break;
                    }
                }
                lock.unlock();
                std::string error;
                if (!sink_->open(error)) {
                    const auto now = Clock::now();
                    clear_queue();
                    report_failure(error.empty() ? std::string("打开转发端点失败") : error, now);
                    next_open = now + kRetryPeriod;
                    continue;
                }
                opened = true;
                SPDLOG_INFO("导引头状态报文转发已连接: pod_status_forward_url={}", destination_);
            }

            PodFrame frame;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                wake_.wait(lock, [this]() { return !running_ || !queue_.empty(); });
                if (!running_) {
                    break;
                }
                frame = std::move(queue_.front());
                queue_.pop_front();
            }
            std::string error;
            if (!sink_->send(frame, error)) {
                const auto now = Clock::now();
                sink_->close();
                opened = false;
                clear_queue();
                report_failure(error.empty() ? std::string("发送状态帧失败") : error, now);
                next_open = now + kRetryPeriod;
            }
        }
        sink_->close();
    }

    std::unique_ptr<PodFrameSink> sink_;
    std::string destination_;
    std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<PodFrame> queue_;
    bool running_ = false;
    std::thread worker_;
    std::size_t dropped_since_log_ = 0;
    Clock::time_point next_queue_log_{};
    std::string last_error_;
    Clock::time_point next_failure_log_{};
};

}  // namespace

std::unique_ptr<PodFrameForwarder> make_pod_frame_forwarder(std::string_view url, std::string& error) {
    constexpr std::string_view udp_prefix = "udp://";
    constexpr std::string_view serial_prefix = "serial://";
    if (url.substr(0, udp_prefix.size()) == udp_prefix) {
        const auto endpoint = url.substr(udp_prefix.size());
        const auto separator = endpoint.rfind(':');
        if (separator == std::string_view::npos || separator == 0 || separator + 1 == endpoint.size()) {
            error = "pod_status_forward_url 缺少 UDP 主机或端口";
            return nullptr;
        }
        const auto host = endpoint.substr(0, separator);
        const auto port_text = endpoint.substr(separator + 1);
        std::uint16_t port = 0;
        asio::ip::address_v4 address;
        if (!detail::parse_port(port_text, port) || !detail::parse_unicast_ipv4(host, address)) {
            error = "pod_status_forward_url 的 UDP 地址无效";
            return nullptr;
        }
        return make_pod_frame_forwarder(
            std::make_unique<UdpFrameSink>(std::string(host), std::to_string(port)), std::string(url));
    }
    if (url.substr(0, serial_prefix.size()) == serial_prefix) {
        std::string device;
        unsigned baud = 0;
        if (!detail::parse_serial_endpoint(url.substr(serial_prefix.size()), "pod_status_forward_url", device, baud,
                                           error)) {
            return nullptr;
        }
        return make_pod_frame_forwarder(std::make_unique<SerialFrameSink>(std::move(device), baud), std::string(url));
    }
    error = "pod_status_forward_url 的传输类型仅支持 udp:// 或 serial://";
    return nullptr;
}

std::unique_ptr<PodFrameForwarder> make_pod_frame_forwarder(std::unique_ptr<PodFrameSink> sink,
                                                            std::string destination) {
    if (!sink) {
        return nullptr;
    }
    return std::make_unique<AsyncPodFrameForwarder>(std::move(sink), std::move(destination));
}

}  // namespace plane::camera
