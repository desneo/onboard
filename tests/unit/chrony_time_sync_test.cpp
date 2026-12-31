#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>

#include "flight_control/chrony_time_sync.h"

namespace {

using plane::flight_control::ChronySockSample;
using plane::flight_control::ChronySockSender;
using plane::flight_control::GpsTimeSync;
using plane::flight_control::GpsTimeSyncConfig;
using plane::flight_control::GpsTimeSyncGate;
using plane::flight_control::GpsTimeSyncPauseReason;
using plane::flight_control::kChronySockMagic;
using Clock = GpsTimeSync::Clock;
using namespace std::chrono_literals;

void require(bool condition, const char* detail) {
    if (!condition) {
        throw std::runtime_error(detail);
    }
}

struct timeval make_tv(std::int64_t sec, std::int64_t usec) {
    struct timeval tv{};
    tv.tv_sec = static_cast<time_t>(sec);
    tv.tv_usec = static_cast<suseconds_t>(usec);
    return tv;
}

GpsTimeSyncGate ground_idle_gate() {
    GpsTimeSyncGate gate{};
    gate.task_or_command_active = false;
    gate.armed_known = true;
    gate.armed = false;
    gate.ground_known = true;
    gate.on_ground = true;
    return gate;
}

void test_disabled_and_invalid_wall_clock() {
    GpsTimeSyncConfig disabled_cfg{};
    disabled_cfg.enabled = false;
    GpsTimeSync disabled_sync(disabled_cfg);
    auto mono = Clock::now();
    require(!disabled_sync.observe_gps_fix(3, 12, mono), "关闭态不应报 fix 退化");
    const auto d = disabled_sync.observe_system_time(1798706971000000ULL, mono, make_tv(1798706971, 0),
                                                     ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::Disabled && !d.sample, "关闭态必须返回 Disabled");

    GpsTimeSync enabled_sync(GpsTimeSyncConfig{true, "/run/chrony/plane-gps.sock"});
    enabled_sync.observe_gps_fix(3, 12, mono);
    const auto bad_wall = enabled_sync.observe_system_time(1798706971000000ULL, mono, make_tv(1798706971, 1000000),
                                                           ground_idle_gate());
    require(bad_wall.outcome == GpsTimeSync::Outcome::InvalidWallClock && !bad_wall.sample,
            "非法 tv_usec 必须返回 InvalidWallClock");
}

void test_ground_only_gate_and_recovery() {
    GpsTimeSync sync(GpsTimeSyncConfig{true, "/run/chrony/plane-gps.sock"});
    auto mono = Clock::now();
    std::uint64_t utc_us = 1798706971000000ULL;
    const std::int64_t board_lag_us = 24750000;  // 本机偏慢 24.75 s
    auto wall_for = [&](std::uint64_t u) {
        const std::uint64_t local_us = u - static_cast<std::uint64_t>(board_lag_us);
        return make_tv(static_cast<std::int64_t>(local_us / 1000000ULL),
                       static_cast<std::int64_t>(local_us % 1000000ULL));
    };

    sync.observe_gps_fix(3, 12, mono);

    // 1) 未收到 armed/ground 遥测时必须暂停
    GpsTimeSyncGate unknown_gate = ground_idle_gate();
    unknown_gate.armed_known = false;
    auto d = sync.observe_system_time(utc_us, mono, wall_for(utc_us), unknown_gate);
    require(d.outcome == GpsTimeSync::Outcome::PausedByTaskOrFlight &&
                d.pause_reason == GpsTimeSyncPauseReason::WaitingFlightTelemetry && !d.sample,
            "未知解锁状态时必须暂停投递");

    // 2) 地面上锁空闲态：连续 3 帧稳定后产出样本
    d = sync.observe_system_time(utc_us, mono, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::WarmingUp && !d.sample, "第 1 帧应处于预热态");

    // 相同时间戳重复帧被忽略且不破坏预热计数
    d = sync.observe_system_time(utc_us, mono + 50ms, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::Duplicate && !d.sample, "重复帧应返回 Duplicate");

    mono += 200ms;
    utc_us += 200000ULL;
    d = sync.observe_system_time(utc_us, mono, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::WarmingUp && !d.sample, "第 2 帧应处于预热态");

    mono += 200ms;
    utc_us += 200000ULL;
    d = sync.observe_system_time(utc_us, mono, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::ReadyToSend && d.sample.has_value(), "第 3 帧应产出待发样本");
    require(d.sample->magic == kChronySockMagic && d.sample->pulse == 0 && d.sample->leap == 0, "SOCK 样本字段异常");
    require(std::abs(d.sample->offset - 24.75) < 1e-9, "整数秒/微秒差计算的 offset 应精确等于 +24.75 s");

    // 3) 负偏差（本机偏快 12.345 ms）同样精确
    mono += 200ms;
    utc_us += 200000ULL;
    const std::uint64_t fast_local_us = utc_us + 12345ULL;
    const auto fast_wall = make_tv(static_cast<std::int64_t>(fast_local_us / 1000000ULL),
                                   static_cast<std::int64_t>(fast_local_us % 1000000ULL));
    d = sync.observe_system_time(utc_us, mono, fast_wall, ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::ReadyToSend && d.sample.has_value() &&
                std::abs(d.sample->offset - (-0.012345)) < 1e-9,
            "本机偏快时 offset 应精确为 -0.012345 s");

    // 4) 一旦开始执行任务，即使在地面未解锁且偏差极小，也必须立即暂停投递
    mono += 200ms;
    utc_us += 200000ULL;
    GpsTimeSyncGate task_gate = ground_idle_gate();
    task_gate.task_or_command_active = true;
    d = sync.observe_system_time(utc_us, mono, fast_wall, task_gate);
    require(d.outcome == GpsTimeSync::Outcome::PausedByTaskOrFlight &&
                d.pause_reason == GpsTimeSyncPauseReason::TaskOrCommandActive && !d.sample,
            "任务执行期间必须停止更新");

    // 5) 飞控解锁或不在地面同样禁止更新
    mono += 200ms;
    utc_us += 200000ULL;
    GpsTimeSyncGate armed_gate = ground_idle_gate();
    armed_gate.armed = true;
    d = sync.observe_system_time(utc_us, mono, fast_wall, armed_gate);
    require(d.outcome == GpsTimeSync::Outcome::PausedByTaskOrFlight &&
                d.pause_reason == GpsTimeSyncPauseReason::Armed && !d.sample,
            "飞控解锁后必须停止更新");

    mono += 200ms;
    utc_us += 200000ULL;
    GpsTimeSyncGate air_gate = ground_idle_gate();
    air_gate.on_ground = false;
    d = sync.observe_system_time(utc_us, mono, fast_wall, air_gate);
    require(d.outcome == GpsTimeSync::Outcome::PausedByTaskOrFlight &&
                d.pause_reason == GpsTimeSyncPauseReason::NotOnGround && !d.sample,
            "不在地面时必须停止更新");

    // 6) 回到地面上锁空闲态后，自动重新预热 3 帧恢复投递
    sync.observe_gps_fix(3, 12, mono);
    for (int i = 0; i < 2; ++i) {
        mono += 200ms;
        utc_us += 200000ULL;
        d = sync.observe_system_time(utc_us, mono, fast_wall, ground_idle_gate());
        require(d.outcome == GpsTimeSync::Outcome::WarmingUp && !d.sample, "恢复地面待命后应重新预热");
    }
    mono += 200ms;
    utc_us += 200000ULL;
    d = sync.observe_system_time(utc_us, mono, fast_wall, ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::ReadyToSend && d.sample.has_value(), "重新预热满 3 帧后应恢复投递");
}

void test_future_spike_and_backward_leap_never_deadlock() {
    GpsTimeSync sync(GpsTimeSyncConfig{true, "/run/chrony/plane-gps.sock"});
    auto mono = Clock::now();
    std::uint64_t utc_us = 1798706971000000ULL;
    const auto wall_for = [](std::uint64_t u) {
        return make_tv(static_cast<std::int64_t>(u / 1000000ULL), static_cast<std::int64_t>(u % 1000000ULL));
    };

    sync.observe_gps_fix(3, 12, mono);
    for (int i = 0; i < 3; ++i) {
        mono += 200ms;
        utc_us += 200000ULL;
        sync.observe_system_time(utc_us, mono, wall_for(utc_us), ground_idle_gate());
    }

    // 1) 单帧落入合法区间内的脏未来时间（2039 年）：触发 ClockJumpReset，随后正常 2026 年帧回退触发重设基线并恢复，绝不永久锁死
    mono += 200ms;
    const std::uint64_t dirty_future_us = 2177452800000000ULL;  // 2039-01-01
    auto d = sync.observe_system_time(dirty_future_us, mono, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::ClockJumpReset && !d.sample, "未来脏包应触发 ClockJumpReset");

    mono += 200ms;
    utc_us += 400000ULL;
    d = sync.observe_system_time(utc_us, mono, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::ClockJumpReset && !d.sample && d.delta_unix_ms < 0.0,
            "恢复 2026 帧相对 2039 基线回退时必须重设基线而非永久卡死");

    mono += 200ms;
    utc_us += 200000ULL;
    d = sync.observe_system_time(utc_us, mono, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::WarmingUp, "重设基线后第 2 帧应进入预热");

    mono += 200ms;
    utc_us += 200000ULL;
    d = sync.observe_system_time(utc_us, mono, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::ReadyToSend && d.sample.has_value(),
            "重设基线满 3 帧后必须恢复正常投递");

    // 2) u-blox 闰秒修正向后跳变 18 s：同样自动重置基线并在 3 帧后恢复
    mono += 200ms;
    utc_us -= 18000000ULL;
    d = sync.observe_system_time(utc_us, mono, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::ClockJumpReset && !d.sample, "闰秒回跳应重置基线");

    mono += 200ms;
    utc_us += 200000ULL;
    require(sync.observe_system_time(utc_us, mono, wall_for(utc_us), ground_idle_gate()).outcome ==
                GpsTimeSync::Outcome::WarmingUp,
            "闰秒回跳后第 2 帧预热");
    mono += 200ms;
    utc_us += 200000ULL;
    require(sync.observe_system_time(utc_us, mono, wall_for(utc_us), ground_idle_gate()).outcome ==
                GpsTimeSync::Outcome::ReadyToSend,
            "闰秒回跳后第 3 帧必须恢复投递");

    // 3) 超过 5 s 断流同样重置预热
    mono += 6000ms;
    utc_us += 6000000ULL;
    sync.observe_gps_fix(3, 12, mono);
    d = sync.observe_system_time(utc_us, mono, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::ClockJumpReset && !d.sample, "超过 5 s 断流应触发重设基线");

    // 4) GPS Fix 从 3 跌至 2 应报告退化并拒绝投递
    require(sync.observe_gps_fix(2, 5, mono), "从 3D Fix 跌至 2D Fix 应返回退化标志");
    d = sync.observe_system_time(utc_us + 200000ULL, mono + 200ms, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::WaitingGpsFix, "2D Fix 下必须等待 3D Fix");

    // 5) 非法 UTC（boot time）被拒绝
    sync.observe_gps_fix(3, 12, mono + 300ms);
    d = sync.observe_system_time(3536138681ULL, mono + 400ms, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::InvalidUtcRange, "boot time 必须被 UTC 范围门控拦截");

    // 6) GPS Fix 超过 3 s 未更新失效
    d = sync.observe_system_time(utc_us + 4000000ULL, mono + 4000ms, wall_for(utc_us), ground_idle_gate());
    require(d.outcome == GpsTimeSync::Outcome::WaitingGpsFix, "GPS Fix 超 3 s 必须过期拦截");
}

void test_unix_dgram_sender_edges() {
    ChronySockSender sender;
    ChronySockSample out{};
    out.tv = make_tv(1798706947, 123456);
    out.offset = 24.7285;
    out.pulse = 0;
    out.leap = 0;
    out._pad = 0;
    out.magic = kChronySockMagic;

    int err_no = 0;
    require(!sender.send("", out, err_no) && err_no == EINVAL, "空路径应返回 EINVAL");
    require(!sender.send("/" + std::string(sizeof(sockaddr_un::sun_path), 'a'), out, err_no) && err_no == EINVAL,
            "超长 sun_path 应返回 EINVAL");

    const std::string missing_path = "/tmp/plane-chrony-missing-" + std::to_string(::getpid()) + ".sock";
    ::unlink(missing_path.c_str());
    require(!sender.send(missing_path, out, err_no) && err_no == ENOENT, "缺失目标 socket 应返回 ENOENT");

    const std::string sock_path = "/tmp/plane-chrony-sock-test-" + std::to_string(::getpid()) + ".sock";
    ::unlink(sock_path.c_str());

    const int srv = ::socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    require(srv >= 0, "创建测试 Unix DGRAM 套接字失败");
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::memcpy(addr.sun_path, sock_path.c_str(), sock_path.size() + 1);
    if (::bind(srv, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(srv);
        ::unlink(sock_path.c_str());
        throw std::runtime_error("绑定测试 Unix 套接字失败");
    }

    require(sender.send(sock_path, out, err_no) && err_no == 0, "ChronySockSender 首次发送失败");
    sender.close_fd();
    require(sender.send(sock_path, out, err_no) && err_no == 0, "close_fd 后应能自动重建 fd 重发成功");

    ChronySockSample in{};
    const ssize_t n = ::recv(srv, &in, sizeof(in), 0);
    ::close(srv);
    ::unlink(sock_path.c_str());
    require(n == static_cast<ssize_t>(sizeof(ChronySockSample)), "接收样本字节数不等于 40");
    require(in.tv.tv_sec == out.tv.tv_sec && in.tv.tv_usec == out.tv.tv_usec &&
                std::abs(in.offset - out.offset) < 1e-12 && in.pulse == 0 && in.leap == 0 &&
                in.magic == kChronySockMagic,
            "Unix DGRAM 收发样本内容不一致");
}

}  // namespace

int main() {
    try {
        test_disabled_and_invalid_wall_clock();
        test_ground_only_gate_and_recovery();
        test_future_spike_and_backward_leap_never_deadlock();
        test_unix_dgram_sender_edges();
    } catch (const std::exception& ex) {
        std::cerr << "chrony_time_sync_test 失败: " << ex.what() << '\n';
        return 1;
    }
    return 0;
}
