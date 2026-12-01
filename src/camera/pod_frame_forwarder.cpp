#include "camera/pod_frame_forwarder.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <spdlog/spdlog.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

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
        if (socket_ >= 0) {
            return true;
        }
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        hints.ai_flags = AI_NUMERICHOST | AI_NUMERICSERV;
        addrinfo* addresses = nullptr;
        const int result = ::getaddrinfo(host_.c_str(), port_.c_str(), &hints, &addresses);
        if (result != 0) {
            error = std::string("解析转发 UDP 地址失败：") + ::gai_strerror(result);
            return false;
        }
        const std::unique_ptr<addrinfo, decltype(&::freeaddrinfo)> address_list(addresses, ::freeaddrinfo);
        int last_error = EADDRNOTAVAIL;
        for (const auto* address = address_list.get(); address != nullptr; address = address->ai_next) {
            const int fd = ::socket(address->ai_family, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC,
                                    address->ai_protocol);
            if (fd < 0) {
                last_error = errno;
                continue;
            }
            if (::connect(fd, address->ai_addr, address->ai_addrlen) == 0) {
                socket_ = fd;
                return true;
            }
            last_error = errno;
            ::close(fd);
        }
        error = std::string("打开转发 UDP 端点失败：") + std::strerror(last_error);
        return false;
    }

    bool send(const PodFrame& frame, std::string& error) override {
        ssize_t sent;
        do {
            sent = ::send(socket_, frame.data(), frame.size(), 0);
        } while (sent < 0 && errno == EINTR);
        if (sent < 0) {
            error = std::string("转发 UDP 状态帧失败：") + std::strerror(errno);
            return false;
        }
        if (static_cast<std::size_t>(sent) != frame.size()) {
            error = "转发 UDP 状态帧未完整发送";
            return false;
        }
        return true;
    }

    void close() override {
        if (socket_ >= 0) {
            ::close(socket_);
            socket_ = -1;
        }
    }

   private:
    std::string host_;
    std::string port_;
    int socket_ = -1;
};

std::optional<speed_t> serial_speed(unsigned baud) {
    switch (baud) {
        case 50: return B50;
        case 75: return B75;
        case 110: return B110;
        case 134: return B134;
        case 150: return B150;
        case 200: return B200;
        case 300: return B300;
        case 600: return B600;
        case 1200: return B1200;
        case 1800: return B1800;
        case 2400: return B2400;
        case 4800: return B4800;
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
#ifdef B230400
        case 230400: return B230400;
#endif
#ifdef B460800
        case 460800: return B460800;
#endif
#ifdef B500000
        case 500000: return B500000;
#endif
#ifdef B576000
        case 576000: return B576000;
#endif
#ifdef B921600
        case 921600: return B921600;
#endif
#ifdef B1000000
        case 1000000: return B1000000;
#endif
#ifdef B1152000
        case 1152000: return B1152000;
#endif
#ifdef B1500000
        case 1500000: return B1500000;
#endif
#ifdef B2000000
        case 2000000: return B2000000;
#endif
#ifdef B2500000
        case 2500000: return B2500000;
#endif
#ifdef B3000000
        case 3000000: return B3000000;
#endif
#ifdef B3500000
        case 3500000: return B3500000;
#endif
#ifdef B4000000
        case 4000000: return B4000000;
#endif
        default: return std::nullopt;
    }
}

class SerialFrameSink final : public PodFrameSink {
   public:
    SerialFrameSink(std::string device, speed_t speed) : device_(std::move(device)), speed_(speed) {}
    ~SerialFrameSink() override { close(); }

    bool open(std::string& error) override {
        if (fd_ >= 0) {
            return true;
        }
        const int fd = ::open(device_.c_str(), O_WRONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) {
            error = std::string("打开转发串口失败：") + std::strerror(errno);
            return false;
        }
        termios options{};
        if (::tcgetattr(fd, &options) != 0) {
            error = std::string("读取转发串口参数失败：") + std::strerror(errno);
            ::close(fd);
            return false;
        }
        ::cfmakeraw(&options);
        options.c_cflag |= CLOCAL | CREAD | CS8;
        options.c_cflag &= static_cast<tcflag_t>(~(PARENB | CSTOPB | CSIZE));
        options.c_cflag |= CS8;
#ifdef CRTSCTS
        options.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
#endif
        options.c_iflag &= static_cast<tcflag_t>(~(IXON | IXOFF | IXANY));
        if (::cfsetispeed(&options, speed_) != 0 || ::cfsetospeed(&options, speed_) != 0 ||
            ::tcsetattr(fd, TCSANOW, &options) != 0) {
            error = std::string("设置转发串口参数失败：") + std::strerror(errno);
            ::close(fd);
            return false;
        }
        fd_ = fd;
        return true;
    }

    bool send(const PodFrame& frame, std::string& error) override {
        const auto deadline = Clock::now() + kSerialWriteTimeout;
        std::size_t offset = 0;
        while (offset < frame.size()) {
            ssize_t written;
            do {
                written = ::write(fd_, frame.data() + offset, frame.size() - offset);
            } while (written < 0 && errno == EINTR);
            if (written > 0) {
                offset += static_cast<std::size_t>(written);
                continue;
            }
            if (written < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                error = std::string("写入转发串口失败：") + std::strerror(errno);
                return false;
            }
            const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
            if (remaining <= 0ms) {
                error = "写入转发串口超时";
                return false;
            }
            pollfd writable{fd_, POLLOUT, 0};
            const int timeout_ms = static_cast<int>(std::min(remaining, 100ms).count());
            int result;
            do {
                result = ::poll(&writable, 1, timeout_ms);
            } while (result < 0 && errno == EINTR);
            if (result < 0) {
                error = std::string("等待转发串口可写失败：") + std::strerror(errno);
                return false;
            }
        }
        return true;
    }

    void close() override {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

   private:
    std::string device_;
    speed_t speed_{};
    int fd_ = -1;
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

bool parse_port(std::string_view text, unsigned& port) {
    const auto result = std::from_chars(text.data(), text.data() + text.size(), port);
    return result.ec == std::errc{} && result.ptr == text.data() + text.size() && port > 0 && port <= 65535;
}

}  // namespace

std::unique_ptr<PodFrameForwarder> make_pod_frame_forwarder(std::string_view url, std::string& error) {
    constexpr std::string_view udp_prefix = "udp://";
    constexpr std::string_view serial_prefix = "serial://";
    if (url.substr(0, udp_prefix.size()) == udp_prefix) {
        auto endpoint = url.substr(udp_prefix.size());
        const auto separator = endpoint.rfind(':');
        if (separator == std::string_view::npos || separator == 0 || separator + 1 == endpoint.size()) {
            error = "pod_status_forward_url 缺少 UDP 主机或端口";
            return nullptr;
        }
        const auto host = endpoint.substr(0, separator);
        const auto port_text = endpoint.substr(separator + 1);
        unsigned port = 0;
        in_addr address{};
        const std::string host_text(host);
        const bool parsed_host = ::inet_pton(AF_INET, host_text.c_str(), &address) == 1;
        const auto first_octet = ntohl(address.s_addr) >> 24;
        if (!parse_port(port_text, port) || !parsed_host || first_octet == 0 || first_octet == 127 ||
            first_octet >= 224) {
            error = "pod_status_forward_url 的 UDP 地址无效";
            return nullptr;
        }
        return make_pod_frame_forwarder(
            std::make_unique<UdpFrameSink>(host_text, std::to_string(port)), std::string(url));
    }
    if (url.substr(0, serial_prefix.size()) == serial_prefix) {
        const auto endpoint = url.substr(serial_prefix.size());
        const auto separator = endpoint.rfind(':');
        if (separator == std::string_view::npos || separator == 0 || separator + 1 == endpoint.size()) {
            error = "pod_status_forward_url 缺少串口设备或波特率";
            return nullptr;
        }
        const auto device = endpoint.substr(0, separator);
        const auto baud_text = endpoint.substr(separator + 1);
        unsigned baud = 0;
        const auto parsed = std::from_chars(baud_text.data(), baud_text.data() + baud_text.size(), baud);
        const auto speed = parsed.ec == std::errc{} && parsed.ptr == baud_text.data() + baud_text.size()
            ? serial_speed(baud) : std::nullopt;
        if (device.empty() || device.front() != '/' ||
            device.find_first_of(" \t\r\n\\?#@") != std::string_view::npos ||
            device.find('\0') != std::string_view::npos || !speed) {
            error = "pod_status_forward_url 的串口设备或波特率无效";
            return nullptr;
        }
        return make_pod_frame_forwarder(
            std::make_unique<SerialFrameSink>(std::string(device), *speed), std::string(url));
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
