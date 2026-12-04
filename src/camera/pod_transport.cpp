#include "camera/pod_transport.h"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <spdlog/spdlog.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <cstring>
#include <utility>

namespace plane::camera {
namespace {

using namespace std::chrono_literals;
using Clock = PodTransport::Clock;

constexpr auto kTcpConnectTimeout = 2s;
constexpr auto kTcpConnectRetryDelay = 1s;
constexpr auto kTcpReconnectDelay = 200ms;
constexpr auto kTcpFirstDataTimeout = 3s;
constexpr auto kTcpTelemetryTimeoutGrace = 1s;
constexpr auto kTcpSendTimeout = 100ms;
constexpr auto kTcpWarnLogPeriod = 5s;

class UdpPodTransport final : public PodTransport {
   public:
    UdpPodTransport(std::string host, std::string port, std::string local_ip, in_addr local_address)
        : host_(std::move(host)),
          port_(std::move(port)),
          local_ip_(std::move(local_ip)),
          local_address_(local_address) {}
    ~UdpPodTransport() override { stop(); }

    bool start(std::string& error) override {
        if (socket_ >= 0) {
            return true;
        }

        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        hints.ai_flags = AI_NUMERICSERV;
        addrinfo* addresses = nullptr;
        const int result = ::getaddrinfo(host_.c_str(), port_.c_str(), &hints, &addresses);
        if (result != 0) {
            error = std::string("解析吊舱 UDP 地址失败：") + ::gai_strerror(result);
            return false;
        }
        const std::unique_ptr<addrinfo, decltype(&::freeaddrinfo)> address_list(addresses, ::freeaddrinfo);

        int last_error = EADDRNOTAVAIL;
        bool bind_failed = false;
        for (const auto* address = address_list.get(); address != nullptr; address = address->ai_next) {
            const int fd = ::socket(address->ai_family, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, address->ai_protocol);
            if (fd < 0) {
                last_error = errno;
                continue;
            }
            sockaddr_in local{};
            local.sin_family = AF_INET;
            local.sin_addr = local_address_;
            if (::bind(fd, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) != 0) {
                last_error = errno;
                bind_failed = true;
                ::close(fd);
                continue;
            }
            bind_failed = false;
            // 已连接的 UDP socket 只接收指定 IP 和端口的数据报，并复用同一个源端口。
            if (::connect(fd, address->ai_addr, address->ai_addrlen) == 0) {
                socket_ = fd;
                return true;
            }
            last_error = errno;
            ::close(fd);
        }
        error = std::string(bind_failed ? "绑定吊舱 UDP 本地地址失败：" : "打开吊舱 UDP 链路失败：") +
                "pod_local_ip=" + local_ip_ + " " + std::strerror(last_error);
        return false;
    }

    bool send(const PodFrame& frame, std::string& error) override {
        if (socket_ < 0) {
            error = "吊舱 UDP 链路未打开";
            return false;
        }
        ssize_t sent;
        do {
            sent = ::send(socket_, frame.data(), frame.size(), 0);
        } while (sent < 0 && errno == EINTR);
        if (sent < 0) {
            error = std::string("发送吊舱 UDP 帧失败：") + std::strerror(errno);
            return false;
        }
        if (static_cast<std::size_t>(sent) != frame.size()) {
            error = "吊舱 UDP 帧未完整发送";
            return false;
        }
        return true;
    }

    bool receive(PodFrame& frame) override {
        if (socket_ < 0) {
            return false;
        }
        std::array<std::uint8_t, 65536> buffer;
        ssize_t size;
        do {
            size = ::recv(socket_, buffer.data(), buffer.size(), MSG_TRUNC);
        } while (size < 0 && errno == EINTR);
        if (size < 0 || static_cast<std::size_t>(size) > buffer.size()) {
            return false;
        }
        frame.assign(buffer.begin(), buffer.begin() + size);
        return true;
    }

    void stop() override {
        if (socket_ >= 0) {
            ::close(socket_);
            socket_ = -1;
        }
    }

   private:
    std::string host_;
    std::string port_;
    std::string local_ip_;
    in_addr local_address_{};
    int socket_ = -1;
};

class TcpPodTransport final : public PodTransport {
   public:
    TcpPodTransport(std::string host, std::string port, std::string local_ip, in_addr local_address)
        : host_(std::move(host)),
          port_(std::move(port)),
          local_ip_(std::move(local_ip)),
          local_address_(local_address) {}
    ~TcpPodTransport() override { stop(); }

    bool is_stream() const override { return true; }

    bool start(std::string& error) override {
        if (state_ == State::Connected || state_ == State::Connecting) {
            return true;
        }
        if (!connect_once(Clock::now(), error)) {
            return false;
        }
        started_ = true;
        return true;
    }

    void poll(Clock::time_point now) override {
        if (!started_) {
            return;
        }
        if (state_ == State::Connecting) {
            pollfd writable{socket_, POLLOUT, 0};
            int ready;
            do {
                ready = ::poll(&writable, 1, 0);
            } while (ready < 0 && errno == EINTR);
            if (ready > 0) {
                int so_error = 0;
                socklen_t length = sizeof(so_error);
                if (::getsockopt(socket_, SOL_SOCKET, SO_ERROR, &so_error, &length) != 0) {
                    so_error = errno;
                }
                if (so_error == 0) {
                    state_ = State::Connected;
                    connected_at_ = now;
                    received_any_data_ = false;
                    stream_reset_ = true;
                    last_warn_error_.clear();
                    SPDLOG_INFO("吊舱 TCP 已连接: pod_control_url=tcp://{}:{} pod_local_ip={}", host_, port_,
                                local_ip_);
                } else {
                    drop_connection(std::string("连接吊舱 TCP 服务端失败：") + std::strerror(so_error), now,
                                    kTcpConnectRetryDelay);
                }
            } else if (ready < 0) {
                drop_connection(std::string("检查吊舱 TCP 建连状态失败：") + std::strerror(errno), now,
                                kTcpConnectRetryDelay);
            } else if (now - connect_started_ >= kTcpConnectTimeout) {
                drop_connection("连接吊舱 TCP 服务端超时", now, kTcpConnectRetryDelay);
            }
            return;
        }
        if (state_ == State::Disconnected) {
            if (now >= next_reconnect_) {
                std::string error;
                if (!connect_once(now, error)) {
                    log_warn_throttled(error, now);
                }
            }
            return;
        }
        if (state_ == State::Connected && !received_any_data_ && now - connected_at_ >= kTcpFirstDataTimeout) {
            drop_connection("吊舱 TCP 建连后未收到遥测，断开重连", now, kTcpReconnectDelay);
        }
    }

    bool consume_stream_reset() override {
        const bool reset = stream_reset_;
        stream_reset_ = false;
        return reset;
    }

    void on_telemetry_timeout(Clock::time_point now) override {
        if (state_ == State::Connected && now - connected_at_ >= kTcpTelemetryTimeoutGrace) {
            drop_connection("吊舱 TCP 遥测超时，断开重连", now, kTcpReconnectDelay);
        }
    }

    bool send(const PodFrame& frame, std::string& error) override {
        if (state_ == State::Connecting) {
            poll(Clock::now());
        }
        if (state_ != State::Connected || socket_ < 0) {
            error = "吊舱 TCP 链路未连接";
            return false;
        }
        const auto deadline = Clock::now() + kTcpSendTimeout;
        std::size_t offset = 0;
        while (offset < frame.size()) {
            ssize_t written;
            do {
                written = ::send(socket_, frame.data() + offset, frame.size() - offset, MSG_NOSIGNAL);
            } while (written < 0 && errno == EINTR);
            if (written > 0) {
                offset += static_cast<std::size_t>(written);
                continue;
            }
            if (written < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                error = std::string("发送吊舱 TCP 帧失败：") + std::strerror(errno);
                drop_connection(error, Clock::now(), kTcpReconnectDelay);
                return false;
            }
            const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
            if (remaining <= 0ms) {
                error = "发送吊舱 TCP 帧超时";
                drop_connection(error, Clock::now(), kTcpReconnectDelay);
                return false;
            }
            pollfd writable{socket_, POLLOUT, 0};
            const int timeout_ms = static_cast<int>(std::min(remaining, 50ms).count());
            int ready;
            do {
                ready = ::poll(&writable, 1, timeout_ms);
            } while (ready < 0 && errno == EINTR);
            if (ready < 0) {
                error = std::string("等待吊舱 TCP 可写失败：") + std::strerror(errno);
                drop_connection(error, Clock::now(), kTcpReconnectDelay);
                return false;
            }
        }
        return true;
    }

    bool receive(PodFrame& frame) override {
        if (state_ != State::Connected || socket_ < 0) {
            return false;
        }
        std::array<std::uint8_t, 4096> buffer;
        ssize_t size;
        do {
            size = ::recv(socket_, buffer.data(), buffer.size(), 0);
        } while (size < 0 && errno == EINTR);
        if (size > 0) {
            received_any_data_ = true;
            frame.assign(buffer.begin(), buffer.begin() + size);
            return true;
        }
        if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            return false;
        }
        const std::string reason = size == 0
                                       ? std::string("吊舱 TCP 对端已断开，准备重连")
                                       : std::string("接收吊舱 TCP 数据失败：") + std::strerror(errno);
        drop_connection(reason, Clock::now(), kTcpReconnectDelay);
        return false;
    }

    void stop() override {
        started_ = false;
        if (socket_ >= 0) {
            ::close(socket_);
            socket_ = -1;
        }
        state_ = State::Disconnected;
        received_any_data_ = false;
        stream_reset_ = true;
        last_warn_error_.clear();
    }

   private:
    enum class State { Disconnected, Connecting, Connected };

    bool connect_once(Clock::time_point now, std::string& error) {
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_STREAM;
        hints.ai_flags = AI_NUMERICSERV;
        addrinfo* addresses = nullptr;
        const int result = ::getaddrinfo(host_.c_str(), port_.c_str(), &hints, &addresses);
        if (result != 0) {
            error = std::string("解析吊舱 TCP 地址失败：") + ::gai_strerror(result);
            next_reconnect_ = now + kTcpConnectRetryDelay;
            return false;
        }
        const std::unique_ptr<addrinfo, decltype(&::freeaddrinfo)> address_list(addresses, ::freeaddrinfo);

        int last_error = EADDRNOTAVAIL;
        bool bind_failed = false;
        for (const auto* address = address_list.get(); address != nullptr; address = address->ai_next) {
            const int fd =
                ::socket(address->ai_family, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, address->ai_protocol);
            if (fd < 0) {
                last_error = errno;
                continue;
            }
            sockaddr_in local{};
            local.sin_family = AF_INET;
            local.sin_addr = local_address_;
            if (::bind(fd, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) != 0) {
                last_error = errno;
                bind_failed = true;
                ::close(fd);
                continue;
            }
            bind_failed = false;
            const int one = 1;
            ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
            ::setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
            const int connected = ::connect(fd, address->ai_addr, address->ai_addrlen);
            if (connected == 0) {
                socket_ = fd;
                state_ = State::Connected;
                connected_at_ = now;
                received_any_data_ = false;
                stream_reset_ = true;
                last_warn_error_.clear();
                SPDLOG_INFO("吊舱 TCP 已连接: pod_control_url=tcp://{}:{} pod_local_ip={}", host_, port_, local_ip_);
                return true;
            }
            if (errno == EINPROGRESS) {
                socket_ = fd;
                state_ = State::Connecting;
                connect_started_ = now;
                received_any_data_ = false;
                return true;
            }
            last_error = errno;
            ::close(fd);
        }
        error = std::string(bind_failed ? "绑定吊舱 TCP 本地地址失败：" : "连接吊舱 TCP 服务端失败：") +
                "pod_local_ip=" + local_ip_ + " " + std::strerror(last_error);
        next_reconnect_ = now + kTcpConnectRetryDelay;
        return false;
    }

    void drop_connection(const std::string& reason, Clock::time_point now, Clock::duration retry_delay) {
        if (socket_ >= 0) {
            ::close(socket_);
            socket_ = -1;
        }
        state_ = State::Disconnected;
        received_any_data_ = false;
        stream_reset_ = true;
        next_reconnect_ = now + retry_delay;
        log_warn_throttled(reason, now);
    }

    void log_warn_throttled(const std::string& message, Clock::time_point now) {
        if (message != last_warn_error_ || now >= next_warn_log_) {
            SPDLOG_WARN("吊舱 TCP 链路异常: pod_control_url=tcp://{}:{} {}", host_, port_, message);
            last_warn_error_ = message;
            next_warn_log_ = now + kTcpWarnLogPeriod;
        }
    }

    std::string host_;
    std::string port_;
    std::string local_ip_;
    in_addr local_address_{};
    int socket_ = -1;
    bool started_ = false;
    bool received_any_data_ = false;
    bool stream_reset_ = false;
    State state_ = State::Disconnected;
    Clock::time_point connect_started_{};
    Clock::time_point connected_at_{};
    Clock::time_point next_reconnect_ = Clock::time_point::min();
    std::string last_warn_error_;
    Clock::time_point next_warn_log_ = Clock::time_point::min();
};

bool parse_host_port(std::string_view endpoint, const char* protocol, std::string& host_out, std::string& port_out,
                     std::string& error) {
    const auto separator = endpoint.rfind(':');
    if (separator == std::string_view::npos || separator == 0 || separator + 1 == endpoint.size()) {
        error = std::string("pod_control_url 缺少 ") + protocol + " 主机或端口";
        return false;
    }
    auto host = endpoint.substr(0, separator);
    const auto port = endpoint.substr(separator + 1);
    unsigned number = 0;
    const auto parsed = std::from_chars(port.data(), port.data() + port.size(), number);
    if (parsed.ec != std::errc{} || parsed.ptr != port.data() + port.size() || number == 0 || number > 65535) {
        error = std::string("pod_control_url 的 ") + protocol + " 端口无效";
        return false;
    }
    if (host.front() == '[' && host.back() == ']') {
        host.remove_prefix(1);
        host.remove_suffix(1);
    } else if (host.find(':') != std::string_view::npos) {
        error = "pod_control_url 的 IPv6 地址须使用方括号";
        return false;
    }
    if (host.empty() || host.find_first_of(" \t\r\n/[]?#@") != std::string_view::npos ||
        host.find('\0') != std::string_view::npos) {
        error = std::string("pod_control_url 的 ") + protocol + " 主机无效";
        return false;
    }
    host_out.assign(host);
    port_out = std::to_string(number);
    return true;
}

}  // namespace

std::unique_ptr<PodTransport> make_pod_transport(std::string_view url, std::string_view local_ip,
                                                 std::string& error) {
    in_addr local_address{};
    if (local_ip.empty()) {
        error = "pod_local_ip 未配置";
        return nullptr;
    }
    const std::string local_ip_text(local_ip);
    const bool local_parsed = ::inet_pton(AF_INET, local_ip_text.c_str(), &local_address) == 1;
    const auto ipv4 = ntohl(local_address.s_addr);
    const auto first_octet = ipv4 >> 24;
    if (!local_parsed || first_octet == 0 || first_octet == 127 || first_octet >= 224) {
        error = "pod_local_ip 不是有效的单播 IPv4 地址: " + local_ip_text;
        return nullptr;
    }
    constexpr std::string_view udp_prefix = "udp://";
    constexpr std::string_view tcp_prefix = "tcp://";
    bool is_tcp = false;
    if (url.substr(0, udp_prefix.size()) == udp_prefix) {
        url.remove_prefix(udp_prefix.size());
    } else if (url.substr(0, tcp_prefix.size()) == tcp_prefix) {
        url.remove_prefix(tcp_prefix.size());
        is_tcp = true;
    } else {
        error = "pod_control_url 的传输类型暂未支持，仅支持 udp:// 或 tcp://";
        return nullptr;
    }
    std::string host;
    std::string port;
    if (!parse_host_port(url, is_tcp ? "TCP" : "UDP", host, port, error)) {
        return nullptr;
    }
    if (is_tcp) {
        return std::make_unique<TcpPodTransport>(std::move(host), std::move(port), local_ip_text, local_address);
    }
    return std::make_unique<UdpPodTransport>(std::move(host), std::move(port), local_ip_text, local_address);
}

}  // namespace plane::camera
