#pragma once

#include <asio/buffer.hpp>
#include <asio/io_context.hpp>
#include <asio/ip/address_v4.hpp>
#include <asio/ip/udp.hpp>
#include <asio/serial_port.hpp>
#include <asio/steady_timer.hpp>
#include <asio/write.hpp>

#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>

#include "camera/pod_transport.h"

namespace plane::camera::detail {

inline void poll_io(asio::io_context& io) {
    if (io.stopped()) {
        io.restart();
    }
    io.poll();
}

inline bool is_unicast_ipv4(const asio::ip::address_v4& address) {
    const auto first_octet = address.to_uint() >> 24;
    return first_octet != 0 && first_octet != 127 && first_octet < 224;
}

inline bool parse_unicast_ipv4(std::string_view text, asio::ip::address_v4& address_out) {
    asio::error_code ec;
    const auto parsed = asio::ip::make_address_v4(text, ec);
    if (ec || !is_unicast_ipv4(parsed)) {
        return false;
    }
    address_out = parsed;
    return true;
}

inline bool parse_port(std::string_view text, std::uint16_t& port_out) {
    unsigned number = 0;
    const auto parsed = std::from_chars(text.data(), text.data() + text.size(), number);
    if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size() || number == 0 || number > 65535) {
        return false;
    }
    port_out = static_cast<std::uint16_t>(number);
    return true;
}

inline bool parse_host_port(std::string_view endpoint, std::string_view key, const char* protocol, std::string& host_out,
                            std::string& port_out, std::string& error) {
    const auto separator = endpoint.rfind(':');
    if (separator == std::string_view::npos || separator == 0 || separator + 1 == endpoint.size()) {
        error = std::string(key) + " 缺少 " + protocol + " 主机或端口";
        return false;
    }
    auto host = endpoint.substr(0, separator);
    const auto port_text = endpoint.substr(separator + 1);
    std::uint16_t port = 0;
    if (!parse_port(port_text, port)) {
        error = std::string(key) + " 的 " + protocol + " 端口无效";
        return false;
    }
    if (host.front() == '[' && host.back() == ']') {
        host.remove_prefix(1);
        host.remove_suffix(1);
    } else if (host.find(':') != std::string_view::npos) {
        error = std::string(key) + " 的 IPv6 地址须使用方括号";
        return false;
    }
    if (host.empty() || host.find_first_of(" \t\r\n/[]?#@") != std::string_view::npos ||
        host.find('\0') != std::string_view::npos) {
        error = std::string(key) + " 的 " + protocol + " 主机无效";
        return false;
    }
    host_out.assign(host);
    port_out = std::to_string(port);
    return true;
}

inline bool is_supported_serial_baud(unsigned baud) {
    if (baud == 0) {
        return false;
    }
    termios storage{};
    asio::error_code ec;
    asio::serial_port_base::baud_rate(baud).store(storage, ec);
    return !ec;
}

inline bool parse_serial_endpoint(std::string_view endpoint, std::string_view key, std::string& device_out,
                                  unsigned& baud_out, std::string& error) {
    const auto separator = endpoint.rfind(':');
    if (separator == std::string_view::npos || separator == 0 || separator + 1 == endpoint.size()) {
        error = std::string(key) + " 缺少串口设备或波特率";
        return false;
    }
    const auto device = endpoint.substr(0, separator);
    const auto baud_text = endpoint.substr(separator + 1);
    unsigned baud = 0;
    const auto parsed = std::from_chars(baud_text.data(), baud_text.data() + baud_text.size(), baud);
    const bool valid_baud = parsed.ec == std::errc{} && parsed.ptr == baud_text.data() + baud_text.size() &&
                            is_supported_serial_baud(baud);
    if (device.empty() || device.front() != '/' || device.find_first_of(" \t\r\n\\?#@") != std::string_view::npos ||
        device.find('\0') != std::string_view::npos || !valid_baud) {
        error = std::string(key) + " 的串口设备或波特率无效";
        return false;
    }
    device_out.assign(device);
    baud_out = baud;
    return true;
}

struct ClearIxanyOption {
    asio::error_code store(termios& storage, asio::error_code& ec) const {
#ifdef IXANY
        storage.c_iflag &= static_cast<tcflag_t>(~IXANY);
#endif
        ec.clear();
        return ec;
    }
};

inline bool open_serial_raw_8n1(asio::serial_port& port, const std::string& device, unsigned baud,
                                std::string_view label, std::string& error) {
    if (port.is_open()) {
        return true;
    }
    asio::error_code ec;
    port.open(device, ec);
    if (ec) {
        error = "打开" + std::string(label) + "失败：" + ec.message();
        return false;
    }
    const auto fail_option = [&](const asio::error_code& option_ec) {
        asio::error_code ignored;
        port.close(ignored);
        error = "设置" + std::string(label) + "参数失败：" + option_ec.message();
        return false;
    };
    if (port.set_option(asio::serial_port_base::baud_rate(baud), ec); ec) {
        return fail_option(ec);
    }
    if (port.set_option(asio::serial_port_base::character_size(8), ec); ec) {
        return fail_option(ec);
    }
    if (port.set_option(asio::serial_port_base::parity(asio::serial_port_base::parity::none), ec); ec) {
        return fail_option(ec);
    }
    if (port.set_option(asio::serial_port_base::stop_bits(asio::serial_port_base::stop_bits::one), ec); ec) {
        return fail_option(ec);
    }
    if (port.set_option(asio::serial_port_base::flow_control(asio::serial_port_base::flow_control::none), ec); ec) {
        return fail_option(ec);
    }
    if (port.set_option(ClearIxanyOption{}, ec); ec) {
        return fail_option(ec);
    }
    return true;
}

inline bool open_connected_udp(asio::io_context& io, asio::ip::udp::socket& socket, const std::string& host,
                               const std::string& port, const std::optional<asio::ip::address_v4>& local_address,
                               std::string_view local_ip, bool numeric_host_only, std::string_view label,
                               std::string& error) {
    if (socket.is_open()) {
        return true;
    }

    auto try_connect = [&](const asio::ip::udp::endpoint& remote, bool& bind_failed, asio::error_code& last_ec) {
        asio::error_code ec;
        socket.open(asio::ip::udp::v4(), ec);
        if (ec) {
            last_ec = ec;
            return false;
        }
        if (local_address) {
            socket.bind(asio::ip::udp::endpoint(*local_address, 0), ec);
            if (ec) {
                bind_failed = true;
                last_ec = ec;
                asio::error_code ignored;
                socket.close(ignored);
                return false;
            }
            bind_failed = false;
        }
        socket.non_blocking(true, ec);
        if (!ec) {
            // 已连接的 UDP socket 只接收指定 IP 和端口的数据报，并复用同一个源端口。
            socket.connect(remote, ec);
        }
        if (!ec) {
            return true;
        }
        last_ec = ec;
        asio::error_code ignored;
        socket.close(ignored);
        return false;
    };

    bool bind_failed = false;
    asio::error_code last_ec = std::make_error_code(std::errc::address_not_available);
    if (numeric_host_only) {
        asio::error_code ec;
        const auto address = asio::ip::make_address_v4(host, ec);
        std::uint16_t port_number = 0;
        if (ec || !parse_port(port, port_number)) {
            error = "解析" + std::string(label) + "地址失败：" + (ec ? ec.message() : std::string("端口无效"));
            return false;
        }
        if (try_connect(asio::ip::udp::endpoint(address, port_number), bind_failed, last_ec)) {
            return true;
        }
    } else {
        asio::ip::udp::resolver resolver(io);
        asio::error_code ec;
        const auto endpoints = resolver.resolve(asio::ip::udp::v4(), host, port, ec);
        if (ec) {
            error = "解析" + std::string(label) + "地址失败：" + ec.message();
            return false;
        }
        for (const auto& entry : endpoints) {
            if (try_connect(entry.endpoint(), bind_failed, last_ec)) {
                return true;
            }
        }
    }

    if (local_address) {
        error = std::string(bind_failed ? "绑定" : "打开") + std::string(label) +
                (bind_failed ? "本地地址失败：" : "链路失败：") + "pod_local_ip=" + std::string(local_ip) + " " +
                last_ec.message();
    } else {
        error = "打开" + std::string(label) + "端点失败：" + last_ec.message();
    }
    return false;
}

template <typename AsyncWriteStream>
bool write_all_with_timeout(asio::io_context& io, AsyncWriteStream& stream, asio::steady_timer& timer,
                            const PodFrame& frame, std::chrono::milliseconds timeout, bool& timed_out,
                            asio::error_code& write_ec) {
    timed_out = false;
    write_ec.clear();
    if (frame.empty()) {
        return true;
    }

    if (io.stopped()) {
        io.restart();
    }
    struct CompletionState {
        bool write_done = false;
        bool timer_done = false;
        bool timed_out = false;
        asio::error_code write_ec;
    };
    auto state = std::make_shared<CompletionState>();

    timer.expires_after(timeout);
    timer.async_wait([&stream, state](const asio::error_code& ec) {
        state->timer_done = true;
        if (!ec && !state->write_done) {
            state->timed_out = true;
            asio::error_code cancel_ec;
            stream.cancel(cancel_ec);
            if (cancel_ec) {
                asio::error_code close_ec;
                stream.close(close_ec);
            }
        }
    });
    asio::async_write(stream, asio::buffer(frame), [&timer, state](const asio::error_code& ec, std::size_t) {
        state->write_ec = ec;
        state->write_done = true;
        timer.cancel();
    });

    while (!state->write_done || !state->timer_done) {
        if (io.stopped()) {
            io.restart();
        }
        if (io.run_one() == 0) {
            break;
        }
    }
    timed_out = state->timed_out;
    write_ec = state->write_ec;
    return state->write_done && !state->write_ec && !state->timed_out;
}

}  // namespace plane::camera::detail
