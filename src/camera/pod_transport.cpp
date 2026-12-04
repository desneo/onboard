#include "camera/pod_transport.h"

#include <asio/ip/tcp.hpp>
#include <asio/ip/udp.hpp>
#include <asio/serial_port.hpp>
#include <asio/steady_timer.hpp>
#include <spdlog/spdlog.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include "camera/asio_io_utils.h"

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

constexpr auto kSerialReconnectDelay = 1s;
constexpr auto kSerialSendTimeout = 100ms;
constexpr auto kSerialWarnLogPeriod = 5s;

constexpr std::size_t kMaxStreamRxChunks = 64;

class UdpPodTransport final : public PodTransport {
   public:
    UdpPodTransport(std::string host, std::string port, std::string local_ip, asio::ip::address_v4 local_address)
        : host_(std::move(host)),
          port_(std::move(port)),
          local_ip_(std::move(local_ip)),
          local_address_(local_address) {}
    ~UdpPodTransport() override { stop(); }

    bool start(std::string& error) override {
        return detail::open_connected_udp(io_, socket_, host_, port_, local_address_, local_ip_,
                                          /*numeric_host_only=*/false, "吊舱 UDP ", error);
    }

    bool send(const PodFrame& frame, std::string& error) override {
        if (!socket_.is_open()) {
            error = "吊舱 UDP 链路未打开";
            return false;
        }
        asio::error_code ec;
        const std::size_t sent = socket_.send(asio::buffer(frame), 0, ec);
        if (ec) {
            error = "发送吊舱 UDP 帧失败：" + ec.message();
            return false;
        }
        if (sent != frame.size()) {
            error = "吊舱 UDP 帧未完整发送";
            return false;
        }
        return true;
    }

    bool receive(PodFrame& frame) override {
        if (!socket_.is_open()) {
            return false;
        }
        asio::error_code ec;
        const std::size_t size = socket_.receive(asio::buffer(rx_buffer_), 0, ec);
        if (ec) {
            return false;
        }
        frame.assign(rx_buffer_.begin(), rx_buffer_.begin() + static_cast<std::ptrdiff_t>(size));
        return true;
    }

    void stop() override {
        if (socket_.is_open()) {
            asio::error_code ignored;
            socket_.close(ignored);
        }
    }

   private:
    std::string host_;
    std::string port_;
    std::string local_ip_;
    asio::ip::address_v4 local_address_;
    asio::io_context io_;
    asio::ip::udp::socket socket_{io_};
    std::array<std::uint8_t, 65536> rx_buffer_{};
};

class TcpPodTransport final : public PodTransport {
   public:
    TcpPodTransport(std::string host, std::string port, std::string local_ip, asio::ip::address_v4 local_address)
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
        const auto now = Clock::now();
        poll_now_ = now;
        if (!connect_once(now, error)) {
            return false;
        }
        started_ = true;
        return true;
    }

    void poll(Clock::time_point now) override {
        if (!started_) {
            return;
        }
        poll_now_ = now;
        detail::poll_io(io_);

        if (state_ == State::Connecting) {
            if (now - connect_started_ >= kTcpConnectTimeout) {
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
        if (state_ != State::Connected || !socket_.is_open()) {
            error = "吊舱 TCP 链路未连接";
            return false;
        }
        bool timed_out = false;
        asio::error_code write_ec;
        if (detail::write_all_with_timeout(io_, socket_, send_timer_, frame, kTcpSendTimeout, timed_out, write_ec)) {
            return true;
        }
        error = timed_out ? std::string("发送吊舱 TCP 帧超时") : ("发送吊舱 TCP 帧失败：" + write_ec.message());
        if (state_ == State::Connected) {
            drop_connection(error, Clock::now(), kTcpReconnectDelay);
        }
        return false;
    }

    bool receive(PodFrame& frame) override {
        if (state_ != State::Connected || !socket_.is_open()) {
            return false;
        }
        if (rx_queue_.empty()) {
            poll_now_ = Clock::now();
            detail::poll_io(io_);
        }
        if (rx_queue_.empty()) {
            return false;
        }
        frame = std::move(rx_queue_.front());
        rx_queue_.pop_front();
        return true;
    }

    void stop() override {
        started_ = false;
        ++connection_gen_;
        send_timer_.cancel();
        if (socket_.is_open()) {
            asio::error_code ignored;
            socket_.close(ignored);
        }
        detail::poll_io(io_);
        rx_queue_.clear();
        state_ = State::Disconnected;
        received_any_data_ = false;
        stream_reset_ = true;
        last_warn_error_.clear();
    }

   private:
    enum class State { Disconnected, Connecting, Connected };

    bool connect_once(Clock::time_point now, std::string& error) {
        asio::ip::tcp::resolver resolver(io_);
        asio::error_code ec;
        const auto endpoints = resolver.resolve(asio::ip::tcp::v4(), host_, port_, ec);
        if (ec) {
            error = "解析吊舱 TCP 地址失败：" + ec.message();
            next_reconnect_ = now + kTcpConnectRetryDelay;
            return false;
        }

        asio::error_code last_ec = std::make_error_code(std::errc::address_not_available);
        bool bind_failed = false;
        for (const auto& entry : endpoints) {
            if (socket_.is_open()) {
                asio::error_code ignored;
                socket_.close(ignored);
            }
            socket_.open(asio::ip::tcp::v4(), ec);
            if (ec) {
                last_ec = ec;
                continue;
            }
            socket_.bind(asio::ip::tcp::endpoint(local_address_, 0), ec);
            if (ec) {
                last_ec = ec;
                bind_failed = true;
                asio::error_code ignored;
                socket_.close(ignored);
                continue;
            }
            bind_failed = false;
            asio::error_code option_ec;
            socket_.set_option(asio::ip::tcp::no_delay(true), option_ec);
            socket_.set_option(asio::socket_base::keep_alive(true), option_ec);

            ++connection_gen_;
            const std::uint64_t gen = connection_gen_;
            rx_queue_.clear();
            state_ = State::Connecting;
            connect_started_ = now;
            received_any_data_ = false;
            socket_.async_connect(entry.endpoint(), [this, gen](const asio::error_code& connect_ec) {
                on_connect(gen, connect_ec);
            });
            return true;
        }
        error = std::string(bind_failed ? "绑定吊舱 TCP 本地地址失败：" : "连接吊舱 TCP 服务端失败：") +
                "pod_local_ip=" + local_ip_ + " " + last_ec.message();
        next_reconnect_ = now + kTcpConnectRetryDelay;
        return false;
    }

    void on_connect(std::uint64_t gen, const asio::error_code& ec) {
        if (gen != connection_gen_ || ec == asio::error::operation_aborted) {
            return;
        }
        if (!ec) {
            state_ = State::Connected;
            connected_at_ = poll_now_;
            received_any_data_ = false;
            stream_reset_ = true;
            last_warn_error_.clear();
            SPDLOG_INFO("吊舱 TCP 已连接: pod_control_url=tcp://{}:{} pod_local_ip={}", host_, port_, local_ip_);
            start_async_read(gen);
            return;
        }
        drop_connection("连接吊舱 TCP 服务端失败：" + ec.message(), poll_now_, kTcpConnectRetryDelay);
    }

    void start_async_read(std::uint64_t gen) {
        socket_.async_read_some(asio::buffer(rx_buffer_), [this, gen](const asio::error_code& ec, std::size_t size) {
            on_read(gen, ec, size);
        });
    }

    void on_read(std::uint64_t gen, const asio::error_code& ec, std::size_t size) {
        if (gen != connection_gen_ || ec == asio::error::operation_aborted) {
            return;
        }
        if (!ec && size > 0) {
            received_any_data_ = true;
            if (rx_queue_.size() >= kMaxStreamRxChunks) {
                rx_queue_.pop_front();
            }
            rx_queue_.emplace_back(rx_buffer_.begin(), rx_buffer_.begin() + static_cast<std::ptrdiff_t>(size));
            start_async_read(gen);
            return;
        }
        const std::string reason = (ec == asio::error::eof || size == 0)
                                       ? std::string("吊舱 TCP 对端已断开，准备重连")
                                       : ("接收吊舱 TCP 数据失败：" + ec.message());
        drop_connection(reason, poll_now_, kTcpReconnectDelay);
    }

    void drop_connection(const std::string& reason, Clock::time_point now, Clock::duration retry_delay) {
        ++connection_gen_;
        send_timer_.cancel();
        if (socket_.is_open()) {
            asio::error_code ignored;
            socket_.close(ignored);
        }
        rx_queue_.clear();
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
    asio::ip::address_v4 local_address_;
    // io_ 必须先于依赖它的 socket_ 与 send_timer_ 声明，保证析构顺序安全。
    asio::io_context io_;
    asio::ip::tcp::socket socket_{io_};
    asio::steady_timer send_timer_{io_};
    std::array<std::uint8_t, 4096> rx_buffer_{};
    std::deque<PodFrame> rx_queue_;
    std::uint64_t connection_gen_ = 0;
    bool started_ = false;
    bool received_any_data_ = false;
    bool stream_reset_ = false;
    State state_ = State::Disconnected;
    Clock::time_point poll_now_{};
    Clock::time_point connect_started_{};
    Clock::time_point connected_at_{};
    Clock::time_point next_reconnect_ = Clock::time_point::min();
    std::string last_warn_error_;
    Clock::time_point next_warn_log_ = Clock::time_point::min();
};

class SerialPodTransport final : public PodTransport {
   public:
    SerialPodTransport(std::string device, unsigned baud) : device_(std::move(device)), baud_(baud) {}
    ~SerialPodTransport() override { stop(); }

    bool is_stream() const override { return true; }

    bool start(std::string& error) override {
        if (port_.is_open()) {
            return true;
        }
        const auto now = Clock::now();
        poll_now_ = now;
        if (!open_port(now, error)) {
            return false;
        }
        started_ = true;
        return true;
    }

    void poll(Clock::time_point now) override {
        if (!started_) {
            return;
        }
        poll_now_ = now;
        detail::poll_io(io_);
        if (!port_.is_open() && now >= next_reconnect_) {
            std::string error;
            if (!open_port(now, error)) {
                log_warn_throttled(error, now);
            }
        }
    }

    bool consume_stream_reset() override {
        const bool reset = stream_reset_;
        stream_reset_ = false;
        return reset;
    }

    bool send(const PodFrame& frame, std::string& error) override {
        if (!port_.is_open()) {
            error = "吊舱串口链路未打开";
            return false;
        }
        bool timed_out = false;
        asio::error_code write_ec;
        if (detail::write_all_with_timeout(io_, port_, send_timer_, frame, kSerialSendTimeout, timed_out, write_ec)) {
            return true;
        }
        error = timed_out ? std::string("发送吊舱串口帧超时") : ("发送吊舱串口帧失败：" + write_ec.message());
        if (port_.is_open()) {
            drop_port(error, Clock::now());
        }
        return false;
    }

    bool receive(PodFrame& frame) override {
        if (!port_.is_open()) {
            return false;
        }
        if (rx_queue_.empty()) {
            poll_now_ = Clock::now();
            detail::poll_io(io_);
        }
        if (rx_queue_.empty()) {
            return false;
        }
        frame = std::move(rx_queue_.front());
        rx_queue_.pop_front();
        return true;
    }

    void stop() override {
        started_ = false;
        ++connection_gen_;
        send_timer_.cancel();
        if (port_.is_open()) {
            asio::error_code ignored;
            port_.close(ignored);
        }
        detail::poll_io(io_);
        rx_queue_.clear();
        stream_reset_ = true;
        last_warn_error_.clear();
    }

   private:
    bool open_port(Clock::time_point now, std::string& error) {
        if (!detail::open_serial_raw_8n1(port_, device_, baud_, "吊舱串口", error)) {
            next_reconnect_ = now + kSerialReconnectDelay;
            return false;
        }
        ++connection_gen_;
        const std::uint64_t gen = connection_gen_;
        rx_queue_.clear();
        stream_reset_ = true;
        last_warn_error_.clear();
        start_async_read(gen);
        SPDLOG_INFO("吊舱串口已打开: pod_control_url=serial://{}:{}", device_, baud_);
        return true;
    }

    void start_async_read(std::uint64_t gen) {
        port_.async_read_some(asio::buffer(rx_buffer_), [this, gen](const asio::error_code& ec, std::size_t size) {
            on_read(gen, ec, size);
        });
    }

    void on_read(std::uint64_t gen, const asio::error_code& ec, std::size_t size) {
        if (gen != connection_gen_ || ec == asio::error::operation_aborted) {
            return;
        }
        if (!ec && size > 0) {
            if (rx_queue_.size() >= kMaxStreamRxChunks) {
                rx_queue_.pop_front();
            }
            rx_queue_.emplace_back(rx_buffer_.begin(), rx_buffer_.begin() + static_cast<std::ptrdiff_t>(size));
            start_async_read(gen);
            return;
        }
        const std::string reason = (ec == asio::error::eof || size == 0)
                                       ? std::string("吊舱串口已断开，准备重连")
                                       : ("接收吊舱串口数据失败：" + ec.message());
        drop_port(reason, poll_now_);
    }

    void drop_port(const std::string& reason, Clock::time_point now) {
        ++connection_gen_;
        send_timer_.cancel();
        if (port_.is_open()) {
            asio::error_code ignored;
            port_.close(ignored);
        }
        rx_queue_.clear();
        stream_reset_ = true;
        next_reconnect_ = now + kSerialReconnectDelay;
        log_warn_throttled(reason, now);
    }

    void log_warn_throttled(const std::string& message, Clock::time_point now) {
        if (message != last_warn_error_ || now >= next_warn_log_) {
            SPDLOG_WARN("吊舱串口链路异常: pod_control_url=serial://{}:{} {}", device_, baud_, message);
            last_warn_error_ = message;
            next_warn_log_ = now + kSerialWarnLogPeriod;
        }
    }

    std::string device_;
    unsigned baud_ = 0;
    // io_ 必须先于依赖它的 port_ 与 send_timer_ 声明，保证析构顺序安全。
    asio::io_context io_;
    asio::serial_port port_{io_};
    asio::steady_timer send_timer_{io_};
    std::array<std::uint8_t, 4096> rx_buffer_{};
    std::deque<PodFrame> rx_queue_;
    std::uint64_t connection_gen_ = 0;
    bool started_ = false;
    bool stream_reset_ = false;
    Clock::time_point poll_now_{};
    Clock::time_point next_reconnect_ = Clock::time_point::min();
    std::string last_warn_error_;
    Clock::time_point next_warn_log_ = Clock::time_point::min();
};

}  // namespace

std::unique_ptr<PodTransport> make_pod_transport(std::string_view url, std::string_view local_ip,
                                                 std::string& error) {
    constexpr std::string_view udp_prefix = "udp://";
    constexpr std::string_view tcp_prefix = "tcp://";
    constexpr std::string_view serial_prefix = "serial://";

    if (url.substr(0, serial_prefix.size()) == serial_prefix) {
        std::string device;
        unsigned baud = 0;
        if (!detail::parse_serial_endpoint(url.substr(serial_prefix.size()), "pod_control_url", device, baud, error)) {
            return nullptr;
        }
        return std::make_unique<SerialPodTransport>(std::move(device), baud);
    }

    bool is_tcp = false;
    if (url.substr(0, udp_prefix.size()) == udp_prefix) {
        url.remove_prefix(udp_prefix.size());
    } else if (url.substr(0, tcp_prefix.size()) == tcp_prefix) {
        url.remove_prefix(tcp_prefix.size());
        is_tcp = true;
    } else {
        error = "pod_control_url 的传输类型暂未支持，仅支持 udp://、tcp:// 或 serial://";
        return nullptr;
    }

    if (local_ip.empty()) {
        error = "pod_local_ip 未配置";
        return nullptr;
    }
    asio::ip::address_v4 local_address;
    if (!detail::parse_unicast_ipv4(local_ip, local_address)) {
        error = "pod_local_ip 不是有效的单播 IPv4 地址: " + std::string(local_ip);
        return nullptr;
    }

    std::string host;
    std::string port;
    if (!detail::parse_host_port(url, "pod_control_url", is_tcp ? "TCP" : "UDP", host, port, error)) {
        return nullptr;
    }
    if (is_tcp) {
        return std::make_unique<TcpPodTransport>(std::move(host), std::move(port), std::string(local_ip),
                                                 local_address);
    }
    return std::make_unique<UdpPodTransport>(std::move(host), std::move(port), std::string(local_ip), local_address);
}

}  // namespace plane::camera
