#include "camera/pod_transport.h"

#include <asio/executor_work_guard.hpp>
#include <asio/ip/tcp.hpp>
#include <asio/ip/udp.hpp>
#include <asio/post.hpp>
#include <asio/serial_port.hpp>
#include <asio/steady_timer.hpp>
#include <asio/write.hpp>
#include <spdlog/spdlog.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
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

constexpr auto kUdpReceiveRetryDelay = 50ms;
constexpr auto kUdpWarnLogPeriod = 5s;
constexpr auto kRxOverflowLogPeriod = 5s;

constexpr auto kSerialReconnectDelay = 1s;
constexpr auto kSerialSendTimeout = 100ms;
constexpr auto kSerialWarnLogPeriod = 5s;

constexpr std::size_t kMaxRxChunks = 64;

struct SendOutcome {
    bool ok = false;
    std::string error;
};

/// 保证单次发送请求对应的 promise 仅完成一次；若回调未执行即析构，也会自动以错误完成避免调用方永久阻塞。
class OneShotSendPromise {
   public:
    explicit OneShotSendPromise(std::promise<SendOutcome> promise) : promise_(std::move(promise)) {}
    ~OneShotSendPromise() { complete({false, "吊舱传输链路已停止"}); }

    void complete(SendOutcome outcome) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (promise_.has_value()) {
            promise_->set_value(std::move(outcome));
            promise_.reset();
        }
    }

   private:
    std::mutex mutex_;
    std::optional<std::promise<SendOutcome>> promise_;
};

/// 在 I/O 线程内执行带超时的异步全量写，避免在 io_.run() 回调链内递归调用 run_one()。
template <typename AsyncWriteStream, typename Callback>
void async_write_with_timeout(AsyncWriteStream& stream, asio::steady_timer& timer, const PodFrame& frame,
                              std::chrono::milliseconds timeout, Callback&& done) {
    if (frame.empty()) {
        done(true, false, asio::error_code{});
        return;
    }
    auto state = std::make_shared<std::pair<bool, std::decay_t<Callback>>>(false, std::forward<Callback>(done));
    timer.expires_after(timeout);
    timer.async_wait([&stream, state](const asio::error_code& ec) {
        if (ec == asio::error::operation_aborted || state->first) {
            return;
        }
        state->first = true;
        asio::error_code cancel_ec;
        stream.cancel(cancel_ec);
        if (cancel_ec) {
            asio::error_code close_ec;
            stream.close(close_ec);
        }
        state->second(false, true, asio::error_code{});
    });
    asio::async_write(stream, asio::buffer(frame), [&timer, state](const asio::error_code& ec, std::size_t) {
        if (state->first) {
            return;
        }
        state->first = true;
        timer.cancel();
        state->second(!ec, false, ec);
    });
}

/// 吊舱传输公共基类：每个传输实例内部维护 1 条专用 Asio I/O 线程，串行处理收发、重连与异步唤醒通知。
class AsyncPodTransportBase : public PodTransport {
   public:
    void set_rx_notify(std::function<void()> callback) override {
        std::lock_guard<std::mutex> lock(rx_mutex_);
        rx_notify_ = std::move(callback);
    }

    bool consume_stream_reset() override {
        return is_stream() && stream_reset_.exchange(false, std::memory_order_acq_rel);
    }

    bool receive(PodFrame& frame) override {
        std::lock_guard<std::mutex> lock(rx_mutex_);
        if (rx_queue_.empty()) {
            return false;
        }
        frame = std::move(rx_queue_.front());
        rx_queue_.pop_front();
        return true;
    }

   protected:
    void prepare_io_for_start() {
        if (io_.stopped()) {
            io_.restart();
        }
    }

    void start_io_thread_locked() {
        if (io_running_ || io_thread_.joinable()) {
            return;
        }
        if (io_.stopped()) {
            io_.restart();
        }
        work_guard_.emplace(asio::make_work_guard(io_));
        io_running_ = true;
        io_thread_ = std::thread([this]() { io_.run(); });
    }

    template <typename Fn>
    bool post_if_running(Fn&& fn) {
        std::lock_guard<std::mutex> lock(lifecycle_mutex_);
        if (!io_running_) {
            return false;
        }
        asio::post(io_, std::forward<Fn>(fn));
        return true;
    }

    template <typename DispatchFn>
    bool send_on_io(std::string_view closed_error, DispatchFn&& dispatch_on_io, std::string& error) {
        std::lock_guard<std::mutex> send_lock(send_mutex_);
        std::promise<SendOutcome> raw_promise;
        auto future = raw_promise.get_future();
        auto completer = std::make_shared<OneShotSendPromise>(std::move(raw_promise));
        if (!post_if_running(
                [fn = std::forward<DispatchFn>(dispatch_on_io), completer]() mutable { fn(completer); })) {
            error = std::string(closed_error);
            return false;
        }
        auto outcome = future.get();
        if (!outcome.ok) {
            error = std::move(outcome.error);
            return false;
        }
        return true;
    }

    template <typename Fn>
    void stop_io_thread_locked(Fn&& close_on_io) {
        const bool was_running = io_running_;
        io_running_ = false;
        if (was_running) {
            asio::post(io_, [this, fn = std::forward<Fn>(close_on_io)]() mutable {
                fn();
                work_guard_.reset();
            });
        }
        std::thread worker = std::move(io_thread_);
        if (worker.joinable()) {
            worker.join();
        } else if (!was_running) {
            close_on_io();
            work_guard_.reset();
        }
        clear_rx();
    }

    void mark_stream_reset() {
        if (is_stream()) {
            stream_reset_.store(true, std::memory_order_release);
        }
    }

    void push_rx(PodFrame frame) {
        std::function<void()> notify;
        bool overflowed = false;
        std::size_t dropped_to_log = 0;
        {
            std::lock_guard<std::mutex> lock(rx_mutex_);
            if (rx_queue_.size() >= kMaxRxChunks) {
                rx_queue_.pop_front();
                overflowed = true;
                ++rx_dropped_since_log_;
                const auto now = Clock::now();
                if (now >= next_rx_overflow_log_) {
                    dropped_to_log = rx_dropped_since_log_;
                    rx_dropped_since_log_ = 0;
                    next_rx_overflow_log_ = now + kRxOverflowLogPeriod;
                }
            }
            rx_queue_.push_back(std::move(frame));
            notify = rx_notify_;
        }
        if (overflowed) {
            mark_stream_reset();
        }
        if (dropped_to_log > 0) {
            SPDLOG_WARN("吊舱接收队列溢出，累计丢弃 {} 块数据", dropped_to_log);
        }
        if (notify) {
            notify();
        }
    }

    void clear_rx() {
        std::lock_guard<std::mutex> lock(rx_mutex_);
        rx_queue_.clear();
    }

    // io_ 必须位于所有绑定它的子成员之前声明，保证派生类对象先于 io_ 析构。
    asio::io_context io_;
    std::optional<asio::executor_work_guard<asio::io_context::executor_type>> work_guard_;
    mutable std::mutex lifecycle_mutex_;
    std::mutex send_mutex_;
    bool io_running_ = false;
    std::mutex rx_mutex_;
    std::deque<PodFrame> rx_queue_;
    std::function<void()> rx_notify_;
    std::size_t rx_dropped_since_log_ = 0;
    Clock::time_point next_rx_overflow_log_ = Clock::time_point::min();
    std::atomic<bool> stream_reset_{false};
    std::thread io_thread_;
};

class UdpPodTransport final : public AsyncPodTransportBase {
   public:
    UdpPodTransport(std::string host, std::string port, std::string local_ip, asio::ip::address_v4 local_address)
        : host_(std::move(host)),
          port_(std::move(port)),
          local_ip_(std::move(local_ip)),
          local_address_(local_address) {}
    ~UdpPodTransport() override { stop(); }

    bool start(std::string& error) override {
        std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
        if (io_running_) {
            return true;
        }
        prepare_io_for_start();
        if (!detail::open_connected_udp(io_, socket_, host_, port_, local_address_, local_ip_,
                                        /*numeric_host_only=*/false, "吊舱 UDP ", error)) {
            return false;
        }
        ++rx_gen_;
        last_warn_error_.clear();
        start_async_receive(rx_gen_);
        start_io_thread_locked();
        return true;
    }

    bool send(const PodFrame& frame, std::string& error) override {
        return send_on_io(
            "吊舱 UDP 链路未打开",
            [this, frame](const std::shared_ptr<OneShotSendPromise>& completer) {
                SendOutcome outcome;
                if (!socket_.is_open()) {
                    outcome.error = "吊舱 UDP 链路未打开";
                } else {
                    asio::error_code ec;
                    const std::size_t sent = socket_.send(asio::buffer(frame), 0, ec);
                    if (ec) {
                        outcome.error = "发送吊舱 UDP 帧失败：" + ec.message();
                    } else if (sent != frame.size()) {
                        outcome.error = "吊舱 UDP 帧未完整发送";
                    } else {
                        outcome.ok = true;
                    }
                }
                completer->complete(std::move(outcome));
            },
            error);
    }

    void stop() override {
        std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
        stop_io_thread_locked([this]() {
            ++rx_gen_;
            rx_retry_timer_.cancel();
            if (socket_.is_open()) {
                asio::error_code ignored;
                socket_.close(ignored);
            }
            last_warn_error_.clear();
        });
    }

   private:
    static bool is_fatal_receive_error(const asio::error_code& ec) {
        return ec == asio::error::bad_descriptor || ec == asio::error::not_socket;
    }

    void log_warn_throttled(const std::string& message, Clock::time_point now) {
        if (message != last_warn_error_ || now >= next_warn_log_) {
            SPDLOG_WARN("吊舱 UDP 接收异常: pod_control_url=udp://{}:{} {}", host_, port_, message);
            last_warn_error_ = message;
            next_warn_log_ = now + kUdpWarnLogPeriod;
        }
    }

    void start_async_receive(std::uint64_t gen) {
        socket_.async_receive(asio::buffer(rx_buffer_), [this, gen](const asio::error_code& ec, std::size_t size) {
            if (gen != rx_gen_ || ec == asio::error::operation_aborted) {
                return;
            }
            if (!ec) {
                if (size > 0) {
                    push_rx(PodFrame(rx_buffer_.begin(), rx_buffer_.begin() + static_cast<std::ptrdiff_t>(size)));
                }
                if (socket_.is_open()) {
                    start_async_receive(gen);
                }
                return;
            }
            log_warn_throttled("接收吊舱 UDP 数据失败：" + ec.message(), Clock::now());
            if (is_fatal_receive_error(ec) || !socket_.is_open()) {
                return;
            }
            rx_retry_timer_.expires_after(kUdpReceiveRetryDelay);
            rx_retry_timer_.async_wait([this, gen](const asio::error_code& timer_ec) {
                if (timer_ec == asio::error::operation_aborted || gen != rx_gen_ || !socket_.is_open()) {
                    return;
                }
                start_async_receive(gen);
            });
        });
    }

    std::string host_;
    std::string port_;
    std::string local_ip_;
    asio::ip::address_v4 local_address_;
    asio::ip::udp::socket socket_{io_};
    asio::steady_timer rx_retry_timer_{io_};
    std::array<std::uint8_t, 65536> rx_buffer_{};
    std::uint64_t rx_gen_ = 0;
    std::string last_warn_error_;
    Clock::time_point next_warn_log_ = Clock::time_point::min();
};

class TcpPodTransport final : public AsyncPodTransportBase {
   public:
    TcpPodTransport(std::string host, std::string port, std::string local_ip, asio::ip::address_v4 local_address)
        : host_(std::move(host)),
          port_(std::move(port)),
          local_ip_(std::move(local_ip)),
          local_address_(local_address) {}
    ~TcpPodTransport() override { stop(); }

    bool is_stream() const override { return true; }

    bool start(std::string& error) override {
        std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
        if (io_running_) {
            return true;
        }
        prepare_io_for_start();
        if (!connect_once_sync(Clock::now(), error)) {
            return false;
        }
        started_ = true;
        start_io_thread_locked();
        return true;
    }

    void on_telemetry_timeout(Clock::time_point /*now*/) override {
        post_if_running([this]() {
            const auto now = Clock::now();
            if (state_ == State::Connected && now - connected_at_ >= kTcpTelemetryTimeoutGrace) {
                drop_connection("吊舱 TCP 遥测超时，断开重连", now, kTcpReconnectDelay);
            }
        });
    }

    bool send(const PodFrame& frame, std::string& error) override {
        auto payload = std::make_shared<PodFrame>(frame);
        return send_on_io(
            "吊舱 TCP 链路未连接",
            [this, payload](const std::shared_ptr<OneShotSendPromise>& completer) {
                if (state_ != State::Connected || !socket_.is_open()) {
                    completer->complete({false, "吊舱 TCP 链路未连接"});
                    return;
                }
                const std::uint64_t gen = connection_gen_;
                async_write_with_timeout(
                    socket_, send_timer_, *payload, kTcpSendTimeout,
                    [this, gen, payload, completer](bool ok, bool timed_out, const asio::error_code& write_ec) {
                        if (ok) {
                            completer->complete({true, {}});
                            return;
                        }
                        std::string err = timed_out ? std::string("发送吊舱 TCP 帧超时")
                                                    : ("发送吊舱 TCP 帧失败：" + write_ec.message());
                        if (gen == connection_gen_ && state_ == State::Connected) {
                            drop_connection(err, Clock::now(), kTcpReconnectDelay);
                        }
                        completer->complete({false, std::move(err)});
                    });
            },
            error);
    }

    void stop() override {
        std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
        stop_io_thread_locked([this]() {
            started_ = false;
            ++connection_gen_;
            resolver_.cancel();
            send_timer_.cancel();
            state_timer_.cancel();
            if (socket_.is_open()) {
                asio::error_code ignored;
                socket_.close(ignored);
            }
            state_ = State::Disconnected;
            received_any_data_ = false;
            mark_stream_reset();
            last_warn_error_.clear();
        });
    }

   private:
    enum class State { Disconnected, Connecting, Connected };

    bool try_make_numeric_endpoint(asio::ip::tcp::endpoint& out) const {
        asio::error_code ec;
        const auto address = asio::ip::make_address_v4(host_, ec);
        std::uint16_t port_num = 0;
        if (ec || !detail::parse_port(port_, port_num)) {
            return false;
        }
        out = asio::ip::tcp::endpoint(address, port_num);
        return true;
    }

    bool connect_endpoint(const asio::ip::tcp::endpoint& remote, bool& bind_failed, asio::error_code& last_ec) {
        asio::error_code ec;
        if (socket_.is_open()) {
            asio::error_code ignored;
            socket_.close(ignored);
        }
        socket_.open(asio::ip::tcp::v4(), ec);
        if (ec) {
            last_ec = ec;
            return false;
        }
        socket_.bind(asio::ip::tcp::endpoint(local_address_, 0), ec);
        if (ec) {
            last_ec = ec;
            bind_failed = true;
            asio::error_code ignored;
            socket_.close(ignored);
            return false;
        }
        bind_failed = false;
        asio::error_code nodelay_ec;
        socket_.set_option(asio::ip::tcp::no_delay(true), nodelay_ec);
        if (nodelay_ec) {
            SPDLOG_WARN("吊舱 TCP 设置 no_delay 失败: pod_control_url=tcp://{}:{} {}", host_, port_,
                        nodelay_ec.message());
        }
        asio::error_code keepalive_ec;
        socket_.set_option(asio::socket_base::keep_alive(true), keepalive_ec);
        if (keepalive_ec) {
            SPDLOG_WARN("吊舱 TCP 设置 keep_alive 失败: pod_control_url=tcp://{}:{} {}", host_, port_,
                        keepalive_ec.message());
        }

        ++connection_gen_;
        const std::uint64_t gen = connection_gen_;
        clear_rx();
        state_ = State::Connecting;
        received_any_data_ = false;
        arm_state_timer(gen, kTcpConnectTimeout, [this, gen]() {
            if (gen == connection_gen_ && state_ == State::Connecting) {
                drop_connection("连接吊舱 TCP 服务端超时", Clock::now(), kTcpConnectRetryDelay);
            }
        });
        socket_.async_connect(remote, [this, gen](const asio::error_code& connect_ec) {
            on_connect(gen, connect_ec);
        });
        return true;
    }

    bool connect_once_sync(Clock::time_point now, std::string& error) {
        static_cast<void>(now);
        asio::error_code last_ec = std::make_error_code(std::errc::address_not_available);
        bool bind_failed = false;
        asio::ip::tcp::endpoint numeric_endpoint;
        if (try_make_numeric_endpoint(numeric_endpoint)) {
            if (connect_endpoint(numeric_endpoint, bind_failed, last_ec)) {
                return true;
            }
        } else {
            asio::error_code ec;
            const auto endpoints = resolver_.resolve(asio::ip::tcp::v4(), host_, port_, ec);
            if (ec) {
                error = "解析吊舱 TCP 地址失败：" + ec.message();
                return false;
            }
            for (const auto& entry : endpoints) {
                if (connect_endpoint(entry.endpoint(), bind_failed, last_ec)) {
                    return true;
                }
            }
        }
        error = std::string(bind_failed ? "绑定吊舱 TCP 本地地址失败：" : "连接吊舱 TCP 服务端失败：") +
                "pod_local_ip=" + local_ip_ + " " + last_ec.message();
        return false;
    }

    void on_connect(std::uint64_t gen, const asio::error_code& ec) {
        if (gen != connection_gen_ || ec == asio::error::operation_aborted) {
            return;
        }
        state_timer_.cancel();
        if (!ec) {
            state_ = State::Connected;
            connected_at_ = Clock::now();
            received_any_data_ = false;
            mark_stream_reset();
            last_warn_error_.clear();
            SPDLOG_INFO("吊舱 TCP 已连接: pod_control_url=tcp://{}:{} pod_local_ip={}", host_, port_, local_ip_);
            arm_state_timer(gen, kTcpFirstDataTimeout, [this, gen]() {
                if (gen == connection_gen_ && state_ == State::Connected && !received_any_data_) {
                    drop_connection("吊舱 TCP 建连后未收到遥测，断开重连", Clock::now(), kTcpReconnectDelay);
                }
            });
            start_async_read(gen);
            return;
        }
        drop_connection("连接吊舱 TCP 服务端失败：" + ec.message(), Clock::now(), kTcpConnectRetryDelay);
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
            if (!received_any_data_) {
                received_any_data_ = true;
                state_timer_.cancel();
            }
            push_rx(PodFrame(rx_buffer_.begin(), rx_buffer_.begin() + static_cast<std::ptrdiff_t>(size)));
            start_async_read(gen);
            return;
        }
        const std::string reason = (ec == asio::error::eof || size == 0)
                                       ? std::string("吊舱 TCP 对端已断开，准备重连")
                                       : ("接收吊舱 TCP 数据失败：" + ec.message());
        drop_connection(reason, Clock::now(), kTcpReconnectDelay);
    }

    void drop_connection(const std::string& reason, Clock::time_point now, Clock::duration retry_delay) {
        ++connection_gen_;
        const std::uint64_t gen = connection_gen_;
        resolver_.cancel();
        send_timer_.cancel();
        state_timer_.cancel();
        if (socket_.is_open()) {
            asio::error_code ignored;
            socket_.close(ignored);
        }
        clear_rx();
        state_ = State::Disconnected;
        received_any_data_ = false;
        mark_stream_reset();
        log_warn_throttled(reason, now);
        if (started_) {
            schedule_reconnect(gen, retry_delay);
        }
    }

    void schedule_reconnect(std::uint64_t gen, Clock::duration delay) {
        arm_state_timer(gen, delay, [this, gen]() {
            if (!started_ || gen != connection_gen_ || state_ != State::Disconnected) {
                return;
            }
            asio::ip::tcp::endpoint numeric_endpoint;
            if (try_make_numeric_endpoint(numeric_endpoint)) {
                bool bind_failed = false;
                asio::error_code last_ec = std::make_error_code(std::errc::address_not_available);
                if (!connect_endpoint(numeric_endpoint, bind_failed, last_ec)) {
                    const std::string error =
                        std::string(bind_failed ? "绑定吊舱 TCP 本地地址失败：" : "连接吊舱 TCP 服务端失败：") +
                        "pod_local_ip=" + local_ip_ + " " + last_ec.message();
                    log_warn_throttled(error, Clock::now());
                    schedule_reconnect(gen, kTcpConnectRetryDelay);
                }
                return;
            }
            // 非纯数字 IPv4 主机在重连路径使用异步解析，避免阻塞 I/O 线程。
            arm_state_timer(gen, kTcpConnectTimeout, [this, gen]() {
                if (started_ && gen == connection_gen_ && state_ == State::Disconnected) {
                    const std::uint64_t next_gen = ++connection_gen_;
                    resolver_.cancel();
                    log_warn_throttled("解析吊舱 TCP 地址超时", Clock::now());
                    schedule_reconnect(next_gen, kTcpConnectRetryDelay);
                }
            });
            resolver_.async_resolve(
                asio::ip::tcp::v4(), host_, port_,
                [this, gen](const asio::error_code& ec, asio::ip::tcp::resolver::results_type results) {
                    if (!started_ || gen != connection_gen_ || ec == asio::error::operation_aborted ||
                        state_ != State::Disconnected) {
                        return;
                    }
                    state_timer_.cancel();
                    if (ec) {
                        log_warn_throttled("解析吊舱 TCP 地址失败：" + ec.message(), Clock::now());
                        schedule_reconnect(gen, kTcpConnectRetryDelay);
                        return;
                    }
                    bool bind_failed = false;
                    asio::error_code last_ec = std::make_error_code(std::errc::address_not_available);
                    for (const auto& entry : results) {
                        if (connect_endpoint(entry.endpoint(), bind_failed, last_ec)) {
                            return;
                        }
                    }
                    const std::string error =
                        std::string(bind_failed ? "绑定吊舱 TCP 本地地址失败：" : "连接吊舱 TCP 服务端失败：") +
                        "pod_local_ip=" + local_ip_ + " " + last_ec.message();
                    log_warn_throttled(error, Clock::now());
                    schedule_reconnect(gen, kTcpConnectRetryDelay);
                });
        });
    }

    template <typename Fn>
    void arm_state_timer(std::uint64_t gen, Clock::duration delay, Fn&& handler) {
        state_timer_.expires_after(delay);
        state_timer_.async_wait(
            [this, gen, fn = std::forward<Fn>(handler)](const asio::error_code& ec) {
                if (ec == asio::error::operation_aborted || gen != connection_gen_) {
                    return;
                }
                fn();
            });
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
    asio::ip::tcp::resolver resolver_{io_};
    asio::ip::tcp::socket socket_{io_};
    asio::steady_timer send_timer_{io_};
    asio::steady_timer state_timer_{io_};
    std::array<std::uint8_t, 4096> rx_buffer_{};
    std::uint64_t connection_gen_ = 0;
    bool started_ = false;
    bool received_any_data_ = false;
    State state_ = State::Disconnected;
    Clock::time_point connected_at_{};
    std::string last_warn_error_;
    Clock::time_point next_warn_log_ = Clock::time_point::min();
};

class SerialPodTransport final : public AsyncPodTransportBase {
   public:
    SerialPodTransport(std::string device, unsigned baud) : device_(std::move(device)), baud_(baud) {}
    ~SerialPodTransport() override { stop(); }

    bool is_stream() const override { return true; }

    bool start(std::string& error) override {
        std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
        if (io_running_) {
            return true;
        }
        prepare_io_for_start();
        if (!open_port(Clock::now(), error)) {
            return false;
        }
        started_ = true;
        start_io_thread_locked();
        return true;
    }

    bool send(const PodFrame& frame, std::string& error) override {
        auto payload = std::make_shared<PodFrame>(frame);
        return send_on_io(
            "吊舱串口链路未打开",
            [this, payload](const std::shared_ptr<OneShotSendPromise>& completer) {
                if (!port_.is_open()) {
                    completer->complete({false, "吊舱串口链路未打开"});
                    return;
                }
                const std::uint64_t gen = connection_gen_;
                async_write_with_timeout(
                    port_, send_timer_, *payload, kSerialSendTimeout,
                    [this, gen, payload, completer](bool ok, bool timed_out, const asio::error_code& write_ec) {
                        if (ok) {
                            completer->complete({true, {}});
                            return;
                        }
                        std::string err = timed_out ? std::string("发送吊舱串口帧超时")
                                                    : ("发送吊舱串口帧失败：" + write_ec.message());
                        if (gen == connection_gen_ && port_.is_open()) {
                            drop_port(err, Clock::now());
                        }
                        completer->complete({false, std::move(err)});
                    });
            },
            error);
    }

    void stop() override {
        std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
        stop_io_thread_locked([this]() {
            started_ = false;
            ++connection_gen_;
            send_timer_.cancel();
            reconnect_timer_.cancel();
            if (port_.is_open()) {
                asio::error_code ignored;
                port_.close(ignored);
            }
            mark_stream_reset();
            last_warn_error_.clear();
        });
    }

   private:
    bool open_port(Clock::time_point /*now*/, std::string& error) {
        if (!detail::open_serial_raw_8n1(port_, device_, baud_, "吊舱串口", error)) {
            return false;
        }
        ++connection_gen_;
        const std::uint64_t gen = connection_gen_;
        clear_rx();
        mark_stream_reset();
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
            push_rx(PodFrame(rx_buffer_.begin(), rx_buffer_.begin() + static_cast<std::ptrdiff_t>(size)));
            start_async_read(gen);
            return;
        }
        const std::string reason = (ec == asio::error::eof || size == 0)
                                       ? std::string("吊舱串口已断开，准备重连")
                                       : ("接收吊舱串口数据失败：" + ec.message());
        drop_port(reason, Clock::now());
    }

    void drop_port(const std::string& reason, Clock::time_point now) {
        ++connection_gen_;
        const std::uint64_t gen = connection_gen_;
        send_timer_.cancel();
        reconnect_timer_.cancel();
        if (port_.is_open()) {
            asio::error_code ignored;
            port_.close(ignored);
        }
        clear_rx();
        mark_stream_reset();
        log_warn_throttled(reason, now);
        if (started_) {
            schedule_reconnect(gen);
        }
    }

    void schedule_reconnect(std::uint64_t gen) {
        reconnect_timer_.expires_after(kSerialReconnectDelay);
        reconnect_timer_.async_wait([this, gen](const asio::error_code& ec) {
            if (ec == asio::error::operation_aborted || !started_ || gen != connection_gen_ || port_.is_open()) {
                return;
            }
            std::string error;
            if (!open_port(Clock::now(), error)) {
                log_warn_throttled(error, Clock::now());
                schedule_reconnect(gen);
            }
        });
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
    asio::serial_port port_{io_};
    asio::steady_timer send_timer_{io_};
    asio::steady_timer reconnect_timer_{io_};
    std::array<std::uint8_t, 4096> rx_buffer_{};
    std::uint64_t connection_gen_ = 0;
    bool started_ = false;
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
