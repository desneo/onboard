#include "camera/pod_driver.h"
#include "camera/pod_frame_forwarder.h"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using namespace std::chrono_literals;
using plane::camera::make_pod_driver;
using plane::camera::make_pod_transport;
using plane::camera::PodDriver;
using plane::camera::PodFrame;
using plane::camera::PodFrameForwarder;
using plane::camera::PodTransport;
using plane::model::PodCommand;
using plane::model::PodCommandType;
using Clock = std::chrono::steady_clock;

void require(bool condition, const char* detail) {
    if (!condition) {
        std::cerr << detail << '\n';
        std::exit(1);
    }
}

class MemoryTransport final : public PodTransport {
   public:
    bool start(std::string&) override { return true; }
    void stop() override { incoming.clear(); }
    bool send(const PodFrame& frame, std::string& error) override {
        ++send_attempts;
        if (fail_on_send_attempt == send_attempts) {
            error = "模拟吊舱发送失败";
            return false;
        }
        outgoing.push_back(frame);
        return true;
    }
    bool receive(PodFrame& frame) override {
        if (incoming.empty()) {
            return false;
        }
        frame = std::move(incoming.front());
        incoming.pop_front();
        return true;
    }

    std::deque<PodFrame> incoming;
    std::vector<PodFrame> outgoing;
    std::size_t send_attempts = 0;
    std::optional<std::size_t> fail_on_send_attempt;
};

class MemoryForwarder final : public PodFrameForwarder {
   public:
    void start() override { running = true; }
    void submit(const PodFrame& frame) override {
        if (running) {
            frames.push_back(frame);
        }
    }
    void stop() override {
        running = false;
        stopped = true;
    }

    bool running = false;
    bool stopped = false;
    std::vector<PodFrame> frames;
};

struct DriverFixture {
    explicit DriverFixture(const char* model, bool enable_forwarding = false) {
        auto memory = std::make_unique<MemoryTransport>();
        transport = memory.get();
        std::unique_ptr<MemoryForwarder> forwarding;
        if (enable_forwarding) {
            forwarding = std::make_unique<MemoryForwarder>();
            forwarder = forwarding.get();
        }
        driver = make_pod_driver(model, std::move(memory), error, std::move(forwarding));
        require(driver && driver->start(error), "启动内存吊舱驱动失败");
    }

    Clock::time_point now{1000ms};
    std::string error;
    MemoryTransport* transport = nullptr;
    MemoryForwarder* forwarder = nullptr;
    std::unique_ptr<PodDriver> driver;
};

void seal(PodFrame& frame, std::size_t begin) {
    frame.back() = 0;
    for (auto i = begin; i < frame.size() - 1; ++i) {
        frame.back() += frame[i];
    }
}

std::uint8_t frame_checksum(const PodFrame& frame, std::size_t begin) {
    std::uint8_t result = 0;
    for (auto index = begin; index < frame.size() - 1; ++index) {
        result += frame[index];
    }
    return result;
}

PodCommand point_command(double x, double y) {
    PodCommand command;
    command.type = PodCommandType::LockClickTarget;
    command.targetX = x;
    command.targetY = y;
    return command;
}

PodFrame aisheng_telemetry(bool locked, unsigned mode = 0, int target_count = 0) {
    PodFrame frame(104, 0);
    frame[0] = 0x55;
    frame[1] = 0xAA;
    frame[2] = 0x68;
    frame[3] = 1;
    frame[5] = 0x50;
    frame[6] = 0xFB;  // -12.00°
    frame[7] = 0xBC;
    frame[8] = 0x02;  // +7.00°
    frame[13] = 0xBB;
    frame[14] = 0xFE;  // -3.25°/s
    frame[15] = 0xC2;
    frame[16] = 0x01;  // +4.50°/s
    frame[26] = locked ? 0x20 : 0x80;
    frame[76] = static_cast<std::uint8_t>((mode & 0x03) << 2);
    for (int index = 0; index < target_count; ++index) {
        frame[28 + index * 12] = 1;
    }
    seal(frame, 3);
    return frame;
}

PodFrame zhongke_telemetry() {
    PodFrame frame(32, 0);
    frame[0] = 0xEE;
    frame[1] = 0x16;
    frame[2] = 0x0C;
    frame[3] = 0x0A;
    frame[4] = 20;
    frame[6] = 40;  // +2.00°
    frame[8] = 0xEC;
    frame[9] = 0xFF;  // -1.00°
    frame[12] = 0x18;
    frame[13] = 0xFC;  // -10.00°
    frame[14] = 0xC2;
    frame[15] = 0x06;  // +17.30°
    frame[22] = 0x96;
    frame[23] = 0xFF;  // -1.06°/s
    frame[24] = 0xFA;
    frame[25] = 0x00;  // +2.50°/s
    frame[28] = 0x80;
    seal(frame, 0);
    return frame;
}

void require_aisheng_burst_at(const MemoryTransport& transport, std::size_t begin, std::uint8_t command,
                              std::uint16_t parameter1, std::uint16_t parameter2, const char* detail) {
    require(transport.outgoing.size() >= begin + 3, detail);
    const auto& first = transport.outgoing[begin];
    require(first.size() == 45 && first[3] == command && first[4] == static_cast<std::uint8_t>(parameter1) &&
                first[5] == static_cast<std::uint8_t>(parameter1 >> 8) &&
                first[6] == static_cast<std::uint8_t>(parameter2) &&
                first[7] == static_cast<std::uint8_t>(parameter2 >> 8) && first.back() == frame_checksum(first, 3) &&
                transport.outgoing[begin + 1] == first && transport.outgoing[begin + 2] == first,
            detail);
}

void require_aisheng_burst(const MemoryTransport& transport, std::size_t begin, std::uint8_t command,
                           std::uint16_t parameter1, std::uint16_t parameter2, const char* detail) {
    require(transport.outgoing.size() == begin + 3, detail);
    require_aisheng_burst_at(transport, begin, command, parameter1, parameter2, detail);
}

void require_zhongke_command_at(const MemoryTransport& transport, std::size_t begin, std::uint8_t command,
                                std::int16_t parameter1, std::int16_t parameter2, const char* detail) {
    require(transport.outgoing.size() >= begin + 1, detail);
    const auto& frame = transport.outgoing[begin];
    const auto raw1 = static_cast<std::uint16_t>(parameter1);
    const auto raw2 = static_cast<std::uint16_t>(parameter2);
    require(frame.size() == 16 && frame[2] == command && frame[3] == static_cast<std::uint8_t>(raw1) &&
                frame[4] == static_cast<std::uint8_t>(raw1 >> 8) && frame[5] == static_cast<std::uint8_t>(raw2) &&
                frame[6] == static_cast<std::uint8_t>(raw2 >> 8) && frame.back() == frame_checksum(frame, 0),
            detail);
}

void require_zhongke_command(const MemoryTransport& transport, std::size_t begin, std::uint8_t command,
                             std::int16_t parameter1, std::int16_t parameter2, const char* detail) {
    require(transport.outgoing.size() == begin + 1, detail);
    require_zhongke_command_at(transport, begin, command, parameter1, parameter2, detail);
}

void test_aisheng() {
    DriverFixture fixture("aisheng_asd2");
    auto& driver = *fixture.driver;
    auto& transport = *fixture.transport;
    auto now = fixture.now;
    require(driver.can_move(), "艾晟未报告机械转动能力");
    require(!driver.apply(PodCommand{PodCommandType::ZeroPitch}, now, fixture.error), "艾晟接受无遥测归零");

    auto bad_frame = aisheng_telemetry(true);
    ++bad_frame.back();
    transport.incoming.push_back(bad_frame);
    require(!driver.tick(now), "艾晟接收校验和错误的帧");
    require(transport.outgoing.size() == 1 && transport.outgoing.back().size() == 45 &&
                transport.outgoing.back()[0] == 0xAA && transport.outgoing.back()[3] == 0,
            "艾晟未发送标准心跳");

    transport.incoming.push_back(aisheng_telemetry(true));
    const auto telemetry = driver.tick(now + 10ms);
    require(telemetry && std::get<double>(telemetry->fields.at("俯仰角（°）")) == -12.0 &&
                std::get<double>(telemetry->fields.at("偏航角（°）")) == 7.0 &&
                telemetry->gimbal && telemetry->gimbal->pitch_deg == -12.0 &&
                telemetry->gimbal->yaw_deg == 7.0 && telemetry->gimbal->pitch_rate_deg_s == -3.25 &&
                telemetry->gimbal->yaw_rate_deg_s == 4.5 &&
                std::get<std::string>(telemetry->fields.at("伺服状态")) == "电锁",
            "艾晟机械角或电锁解码错误");
    require(driver.apply(PodCommand{PodCommandType::ZeroPitch}, now + 11ms, fixture.error) &&
                transport.outgoing.size() == 4 && transport.outgoing.back()[3] == 0x9E,
            "艾晟未在运动前解除电锁");
    require_aisheng_burst(transport, 1, 0x9E, 0, 0, "艾晟运动前解除电锁未连续发送三帧");
    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 12ms);
    require(transport.outgoing.size() == 4, "艾晟在确认解锁之前发送了运动指令");
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 13ms);
    const auto& zero_pitch = transport.outgoing.back();
    require(transport.outgoing.size() == 5 && zero_pitch[3] == 0x90 && zero_pitch[4] == 0xBC &&
                zero_pitch[5] == 0x02 && zero_pitch[6] == 0 && zero_pitch[7] == 0,
            "艾晟俯仰归零未保持偏航角");

    const PodCommand rate{PodCommandType::SetRate, -60, 30};
    require(driver.apply(rate, now + 15ms, fixture.error), "艾晟拒绝双轴速度");
    const auto& speed = transport.outgoing.back();
    require(speed[3] == 0xB1 && speed[4] == 50 && speed[5] == 0 && speed[6] == 0x9C && speed[7] == 0xFF,
            "艾晟双轴速度的符号、量纲或字节序错误");

    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 20ms);
    require(driver.apply(rate, now + 21ms, fixture.error), "艾晟拒绝排队速度");
    require(driver.apply(PodCommand{PodCommandType::SetRate}, now + 22ms, fixture.error), "艾晟拒绝零速");
    const auto stopped_size = transport.outgoing.size();
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 23ms);
    require(transport.outgoing.size() == stopped_size, "艾晟松手后执行了延迟速度指令");

    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 24ms);
    require(driver.apply(PodCommand{PodCommandType::ZeroYaw}, now + 25ms, fixture.error), "艾晟拒绝排队归零");
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 1024ms);
    require(transport.outgoing.back()[3] == 0, "艾晟遥测断流恢复后执行了延迟归零");

    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 1030ms);
    require(driver.apply(PodCommand{PodCommandType::ZeroYaw}, now + 1031ms, fixture.error) &&
                transport.outgoing.back()[3] == 0x9E,
            "艾晟未请求解除电锁");
    const auto retry_begin = transport.outgoing.size();
    driver.tick(now + 1231ms);
    require(transport.outgoing[retry_begin][3] == 0, "艾晟解除电锁重试前未发送周期心跳");
    require_aisheng_burst(transport, retry_begin + 1, 0x9E, 0, 0, "艾晟解除电锁重试未连续发送三帧");
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 1240ms);
    require(transport.outgoing.back()[3] == 0x90, "艾晟重试解锁后未发送待执行指令");

    auto unknown_servo = aisheng_telemetry(true);
    unknown_servo[26] = 0;
    seal(unknown_servo, 3);
    transport.incoming.push_back(unknown_servo);
    driver.tick(now + 1241ms);
    require(!driver.apply(rate, now + 1242ms, fixture.error), "艾晟在未知伺服状态下接受了运动指令");
}

void test_aisheng_discrete_commands() {
    DriverFixture fixture("aisheng_asd2");
    auto& driver = *fixture.driver;
    auto& transport = *fixture.transport;
    const auto now = fixture.now;

    auto status = aisheng_telemetry(true, 2, 2);
    status[4] |= 0x01;
    status[27] = 1;
    seal(status, 3);
    transport.incoming.push_back(status);
    const auto telemetry = driver.tick(now);
    require(telemetry && std::get<std::string>(telemetry->fields.at("导引头模式")) == "自主识别" &&
                std::get<std::int64_t>(telemetry->fields.at("有效目标数")) == 2 &&
                telemetry->auto_lock_enabled == true && telemetry->tracking_valid,
            "艾晟导引头模式或有效目标数解码错误");

    require(driver.apply(point_command(0.5, 0.5), now + 1ms, fixture.error) &&
                transport.outgoing.size() == 4 && transport.outgoing.back()[3] == 0x9E,
            "艾晟电锁状态下点选锁定未先解除电锁");
    require_aisheng_burst(transport, 1, 0x9E, 0, 0, "艾晟点选锁定前解除电锁未连续发送三帧");
    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 2ms);
    require(transport.outgoing.size() == 4, "艾晟在伺服未就绪时发送了点选锁定");
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 3ms);
    require_aisheng_burst(transport, 4, 0xB7, 960, 540, "艾晟点选锁定中心坐标或三连发错误");

    auto begin = transport.outgoing.size();
    require(driver.apply(point_command(0.0, 0.0), now + 4ms, fixture.error), "艾晟拒绝左上边界点选锁定");
    require_aisheng_burst(transport, begin, 0xB7, 0, 0, "艾晟左上边界坐标换算错误");
    begin = transport.outgoing.size();
    require(driver.apply(point_command(1.0, 1.0), now + 5ms, fixture.error), "艾晟拒绝右下边界点选锁定");
    require_aisheng_burst(transport, begin, 0xB7, 1919, 1079, "艾晟右下边界坐标换算错误");

    const auto valid_size = transport.outgoing.size();
    require(!driver.apply(point_command(-0.01, 0.5), now + 6ms, fixture.error) &&
                !driver.apply(point_command(0.5, std::numeric_limits<double>::quiet_NaN()), now + 7ms, fixture.error) &&
                transport.outgoing.size() == valid_size,
            "艾晟接受非法点选坐标或发送了控制帧");

    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::UnlockTarget}, now + 8ms, fixture.error),
            "艾晟拒绝取消锁定");
    require(transport.outgoing.size() == begin + 6, "艾晟取消锁定控制帧数量错误");
    require_aisheng_burst_at(transport, begin, 0xF5, 0, 0, "艾晟取消锁定前未退出自动锁定");
    require_aisheng_burst_at(transport, begin + 3, 0x8E, 0, 0, "艾晟取消锁定三连发错误");
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::EnableDetection}, now + 9ms, fixture.error),
            "艾晟拒绝开启目标检测");
    require_aisheng_burst(transport, begin, 0x3F, 0, 0, "艾晟开启目标检测三连发错误");
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableDetection}, now + 10ms, fixture.error),
            "艾晟拒绝关闭目标检测");
    require_aisheng_burst(transport, begin, 0xF3, 0, 0, "艾晟关闭目标检测三连发错误");
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::EnableElectricLock}, now + 11ms, fixture.error),
            "艾晟拒绝打开电锁");
    require_aisheng_burst(transport, begin, 0xE9, 0, 0, "艾晟打开电锁三连发错误");
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableElectricLock}, now + 12ms, fixture.error),
            "艾晟拒绝关闭电锁");
    require_aisheng_burst(transport, begin, 0x9E, 0, 0, "艾晟关闭电锁三连发错误");

    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 13ms);
    require(driver.apply(point_command(0.5, 0.5), now + 14ms, fixture.error), "艾晟拒绝排队点选锁定");
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::UnlockTarget}, now + 15ms, fixture.error),
            "艾晟拒绝用取消锁定清理待发点选命令");
    require(transport.outgoing.size() == begin + 6, "艾晟清理待发点选命令时控制帧数量错误");
    require_aisheng_burst_at(transport, begin, 0xF5, 0, 0, "艾晟清理待发点选命令时未退出自动锁定");
    require_aisheng_burst_at(transport, begin + 3, 0x8E, 0, 0,
                             "艾晟清理待发点选命令时取消锁定帧错误");
    const auto cancelled_size = transport.outgoing.size();
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 16ms);
    require(transport.outgoing.size() == cancelled_size, "艾晟取消锁定后仍发送了待发点选命令");

    const char* expected_modes[] = {"无", "背景锁定", "自主识别", "自动锁定"};
    for (unsigned mode = 0; mode < 4; ++mode) {
        transport.incoming.push_back(aisheng_telemetry(false, mode));
        const auto sample = driver.tick(now + std::chrono::milliseconds(20 + mode));
        require(sample && std::get<std::string>(sample->fields.at("导引头模式")) == expected_modes[mode],
                "艾晟导引头模式枚举解码错误");
    }
}

void test_aisheng_auto_lock() {
    DriverFixture fixture("aisheng_asd2");
    auto& driver = *fixture.driver;
    auto& transport = *fixture.transport;
    const auto now = fixture.now;

    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now);
    auto begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::AutoLockTarget}, now + 1ms, fixture.error),
            "艾晟拒绝等待解锁的自动锁定");
    require(transport.outgoing.size() == begin + 6, "艾晟电锁状态下自动锁定控制帧数量错误");
    require_aisheng_burst_at(transport, begin, 0x3F, 0, 0, "艾晟自动锁定前未开启检测");
    require_aisheng_burst_at(transport, begin + 3, 0x9E, 0, 0, "艾晟自动锁定前未解除电锁");

    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableDetection}, now + 2ms, fixture.error),
            "艾晟拒绝用关闭检测覆盖待发自动锁定");
    require_aisheng_burst(transport, begin, 0xF3, 0, 0, "艾晟关闭检测帧错误");
    const auto cancelled_size = transport.outgoing.size();
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 3ms);
    require(transport.outgoing.size() == cancelled_size, "艾晟关闭检测后仍发送待发自动锁定");

    const auto apply_auto_lock = [&](Clock::time_point at) {
        const auto offset = transport.outgoing.size();
        require(driver.apply(PodCommand{PodCommandType::AutoLockTarget}, at, fixture.error), "艾晟拒绝自动锁定");
        require(transport.outgoing.size() == offset + 6, "艾晟自动锁定控制帧数量错误");
        require_aisheng_burst_at(transport, offset, 0x3F, 0, 0, "艾晟自动锁定未先开启检测");
        require_aisheng_burst_at(transport, offset + 3, 0x5F, 0, 0, "艾晟自动锁定帧错误");
    };

    apply_auto_lock(now + 4ms);
    begin = transport.outgoing.size();
    const PodCommand rate{PodCommandType::SetRate, 6, -6};
    require(driver.apply(rate, now + 5ms, fixture.error), "艾晟自动锁定后拒绝连续速度");
    require(transport.outgoing.size() == begin + 4, "艾晟连续速度首次退出自动锁定帧数量错误");
    require_aisheng_burst_at(transport, begin, 0xF5, 0, 0, "艾晟连续速度前未退出自动锁定");
    require(transport.outgoing[begin + 3][3] == 0xB1, "艾晟退出自动锁定后未发送连续速度");
    begin = transport.outgoing.size();
    require(driver.apply(rate, now + 6ms, fixture.error) && transport.outgoing.size() == begin + 1 &&
                transport.outgoing.back()[3] == 0xB1,
            "艾晟连续速度重复退出自动锁定");

    apply_auto_lock(now + 7ms);
    begin = transport.outgoing.size();
    require(driver.apply(point_command(0.5, 0.5), now + 8ms, fixture.error), "艾晟自动锁定后拒绝人工点选");
    require(transport.outgoing.size() == begin + 6, "艾晟人工点选退出自动锁定帧数量错误");
    require_aisheng_burst_at(transport, begin, 0xF5, 0, 0, "艾晟人工点选前未退出自动锁定");
    require_aisheng_burst_at(transport, begin + 3, 0xB7, 960, 540, "艾晟人工点选帧错误");

    apply_auto_lock(now + 9ms);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableDetection}, now + 10ms, fixture.error),
            "艾晟自动锁定后拒绝关闭检测");
    require(transport.outgoing.size() == begin + 6, "艾晟关闭检测退出自动锁定帧数量错误");
    require_aisheng_burst_at(transport, begin, 0xF5, 0, 0, "艾晟关闭检测前未退出自动锁定");
    require_aisheng_burst_at(transport, begin + 3, 0xF3, 0, 0, "艾晟关闭检测帧错误");

    apply_auto_lock(now + 11ms);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::UnlockTarget}, now + 12ms, fixture.error),
            "艾晟自动锁定后拒绝取消锁定");
    require(transport.outgoing.size() == begin + 6, "艾晟取消自动锁定帧数量错误");
    require_aisheng_burst_at(transport, begin, 0xF5, 0, 0, "艾晟取消锁定前未退出自动锁定");
    require_aisheng_burst_at(transport, begin + 3, 0x8E, 0, 0, "艾晟取消跟踪帧错误");

    apply_auto_lock(now + 13ms);
    begin = transport.outgoing.size();
    require(driver.apply_task_angles(12.5, -8.25, now + 14ms, fixture.error), "艾晟自动锁定后拒绝任务角度控制");
    require(transport.outgoing.size() == begin + 1 && transport.outgoing.back()[3] == 0x90,
            "艾晟任务角度控制不应退出自动锁定，应直接发送 0x90");
    begin = transport.outgoing.size();
    PodCommand manual_angles{PodCommandType::SetAngles};
    manual_angles.yaw_deg = 5.0;
    manual_angles.pitch_deg = -4.0;
    require(driver.apply(manual_angles, now + 15ms, fixture.error), "艾晟自动锁定后拒绝人工指定角度");
    require(transport.outgoing.size() == begin + 4, "艾晟人工指定角度退出自动锁定帧数量错误");
    require_aisheng_burst_at(transport, begin, 0xF5, 0, 0, "艾晟人工指定角度前未退出自动锁定");
    require(transport.outgoing[begin + 3][3] == 0x90, "艾晟退出自动锁定后未发送人工指定角度");

    // 电锁状态下自动锁定排队期间收到任务角度指令，不应覆盖待发自动锁定，解锁后仍应先发 0x5F。
    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 250ms);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::AutoLockTarget}, now + 251ms, fixture.error),
            "艾晟电锁态拒绝自动锁定");
    require(transport.outgoing.size() == begin + 6, "艾晟电锁态自动锁定控制帧数量错误");
    require_aisheng_burst_at(transport, begin, 0x3F, 0, 0, "艾晟电锁态自动锁定未开启检测");
    require_aisheng_burst_at(transport, begin + 3, 0x9E, 0, 0, "艾晟电锁态自动锁定未解除电锁");
    const auto before_locked_task_angles = transport.outgoing.size();
    require(driver.apply_task_angles(10.0, -5.0, now + 252ms, fixture.error), "艾晟电锁态任务角度调用失败");
    require(transport.outgoing.size() == before_locked_task_angles, "艾晟电锁态重复解电锁不应突破冷却周期");
    begin = transport.outgoing.size();
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 253ms);
    require(transport.outgoing.size() == begin + 3, "艾晟解锁后未发送排队中的自动锁定");
    require_aisheng_burst_at(transport, begin, 0x5F, 0, 0, "艾晟解锁后自动锁定帧被任务角度覆盖");
    begin = transport.outgoing.size();
    require(driver.apply_task_angles(10.0, -5.0, now + 254ms, fixture.error), "艾晟解锁并自动锁定后拒绝任务角度");
    require(transport.outgoing.size() == begin + 1 && transport.outgoing.back()[3] == 0x90,
            "艾晟解锁并自动锁定后任务角度未直接发送 0x90");

    apply_auto_lock(now + 255ms);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::EnableElectricLock}, now + 256ms, fixture.error),
            "艾晟自动锁定后拒绝打开电锁");
    require(transport.outgoing.size() == begin + 6, "艾晟打开电锁退出自动锁定帧数量错误");
    require_aisheng_burst_at(transport, begin, 0xF5, 0, 0, "艾晟打开电锁前未退出自动锁定");
    require_aisheng_burst_at(transport, begin + 3, 0xE9, 0, 0, "艾晟打开电锁帧错误");
}

void test_repeat_send_failure() {
    for (std::size_t failed_frame = 1; failed_frame <= 3; ++failed_frame) {
        DriverFixture fixture("jielian_a2416a");
        auto& transport = *fixture.transport;
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now);
        const auto begin = transport.outgoing.size();
        const auto attempts_before = transport.send_attempts;
        transport.fail_on_send_attempt = attempts_before + failed_frame;
        require(!fixture.driver->apply(PodCommand{PodCommandType::EnableDetection}, fixture.now + 1ms,
                                       fixture.error) &&
                    fixture.error == "模拟吊舱发送失败" &&
                    transport.outgoing.size() == begin + failed_frame - 1 &&
                    transport.send_attempts == attempts_before + failed_frame,
                "离散指令三连发未在指定帧发送失败时立即停止并透传错误");
        for (auto index = begin; index < transport.outgoing.size(); ++index) {
            const auto& frame = transport.outgoing[index];
            require(frame[3] == 0x3F && frame.back() == frame_checksum(frame, 3),
                    "离散指令发送失败前已发帧内容错误");
        }
    }

    {
        DriverFixture fixture("jielian_a2416a");
        auto& transport = *fixture.transport;
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now);
        const auto begin = transport.outgoing.size();
        const auto attempts_before = transport.send_attempts;
        transport.fail_on_send_attempt = attempts_before + 2;
        require(!fixture.driver->apply(PodCommand{PodCommandType::AutoLockTarget}, fixture.now + 1ms,
                                       fixture.error) &&
                    transport.outgoing.size() == begin + 1 && transport.outgoing.back()[3] == 0x3F &&
                    transport.send_attempts == attempts_before + 2,
                "捷联自动锁定开启检测失败后仍发送了自动锁定帧");
    }

    {
        DriverFixture fixture("zhongke_d80");
        auto& transport = *fixture.transport;
        transport.incoming.push_back(zhongke_telemetry());
        fixture.driver->tick(fixture.now);
        const auto begin = transport.outgoing.size();
        const auto attempts_before = transport.send_attempts;
        transport.fail_on_send_attempt = attempts_before + 1;
        require(!fixture.driver->apply(PodCommand{PodCommandType::AutoLockTarget}, fixture.now + 1ms,
                                       fixture.error) &&
                    transport.outgoing.size() == begin && transport.send_attempts == attempts_before + 1,
                "中科自动锁定开启检测失败后仍发送了自动锁定帧");
    }

    {
        DriverFixture fixture("aisheng_asd2");
        auto& transport = *fixture.transport;
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now);
        require(fixture.driver->apply(PodCommand{PodCommandType::AutoLockTarget}, fixture.now + 1ms,
                                      fixture.error),
                "艾晟未进入自动锁定测试状态");
        const auto begin = transport.outgoing.size();
        const auto attempts_before = transport.send_attempts;
        transport.fail_on_send_attempt = attempts_before + 1;
        require(!fixture.driver->apply(point_command(0.5, 0.5), fixture.now + 2ms, fixture.error) &&
                    transport.outgoing.size() == begin && transport.send_attempts == attempts_before + 1,
                "艾晟退出自动锁定失败后仍发送了人工点选帧");
    }

    {
        DriverFixture fixture("aisheng_asd2");
        auto& transport = *fixture.transport;
        transport.incoming.push_back(aisheng_telemetry(true));
        fixture.driver->tick(fixture.now);
        require(fixture.driver->apply(point_command(0.5, 0.5), fixture.now + 1ms, fixture.error),
                "艾晟未接受等待解锁的点选命令");
        transport.fail_on_send_attempt = transport.send_attempts + 2;
        transport.incoming.push_back(aisheng_telemetry(true));
        fixture.driver->tick(fixture.now + 201ms);
        const auto failed_size = transport.outgoing.size();
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now + 202ms);
        require(transport.outgoing.size() == failed_size,
                "艾晟自动解除电锁重试失败后仍执行了待发点选命令");
    }

    {
        DriverFixture fixture("aisheng_asd2");
        auto& transport = *fixture.transport;
        transport.incoming.push_back(aisheng_telemetry(true));
        fixture.driver->tick(fixture.now);
        require(fixture.driver->apply(point_command(0.5, 0.5), fixture.now + 1ms, fixture.error),
                "艾晟未接受等待解锁的点选命令");
        transport.fail_on_send_attempt = transport.send_attempts + 2;
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now + 2ms);
        const auto failed_size = transport.outgoing.size();
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now + 3ms);
        require(transport.outgoing.size() == failed_size, "艾晟待发点选三连发失败后仍继续发送");
    }
}

void test_zhongke() {
    DriverFixture fixture("zhongke_d80");
    auto& driver = *fixture.driver;
    auto& transport = *fixture.transport;
    const auto now = fixture.now;
    auto wrong_header = zhongke_telemetry();
    wrong_header[0] = 0x55;
    seal(wrong_header, 0);
    transport.incoming.push_back(wrong_header);
    require(driver.can_move() && !driver.tick(now), "中科未报告转动能力或接受了错误帧头");
    require(transport.outgoing.size() == 1 && transport.outgoing.back().size() == 16 &&
                transport.outgoing.back()[2] == 0 && transport.outgoing.back().back() == 0x7B,
            "中科未发送空帧保活");

    transport.incoming.push_back(zhongke_telemetry());
    const auto telemetry = driver.tick(now + 1ms);
    require(telemetry && std::get<double>(telemetry->fields.at("俯仰角（°）")) == -10.0 &&
                std::get<double>(telemetry->fields.at("偏航角（°）")) == 17.3 &&
                telemetry->gimbal && telemetry->gimbal->pitch_deg == -10.0 &&
                telemetry->gimbal->yaw_deg == 17.3 && telemetry->gimbal->pitch_rate_deg_s == -1.06 &&
                telemetry->gimbal->yaw_rate_deg_s == 2.5 &&
                std::get<double>(telemetry->fields.at("俯仰失调角（°）")) == -1.0 &&
                std::get<double>(telemetry->fields.at("偏航失调角（°）")) == 2.0 &&
                std::get<bool>(telemetry->fields.at("自检完成")) &&
                std::get<bool>(telemetry->fields.at("目标自动提示")) &&
                std::get<bool>(telemetry->fields.at("电锁模式")) && telemetry->tracking_valid &&
                !telemetry->auto_lock_enabled.has_value(),
            "中科遥测物理量或状态位解码错误");

    require(driver.apply(PodCommand{PodCommandType::SetRate, -30, 40}, now + 2ms, fixture.error), "中科拒绝双轴速度");
    const PodFrame expected_rate{0xEB, 0x90, 0x24, 0xC8, 0, 0x38, 0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 0x9E};
    require(transport.outgoing.back() == expected_rate, "中科双轴速度限幅、字节序或校验和错误");
    require(driver.apply(PodCommand{PodCommandType::ZeroYaw}, now + 3ms, fixture.error), "中科拒绝偏航归零");
    const auto& zero_yaw = transport.outgoing.back();
    require(zero_yaw[2] == 0x26 && zero_yaw[3] == 0 && zero_yaw[4] == 0 && zero_yaw[5] == 0x18 &&
                zero_yaw[6] == 0xFC,
            "中科偏航归零未保持实测俯仰角");
    require(!driver.apply(PodCommand{PodCommandType::SetAngles, 0, 0, 31, 10}, now + 4ms, fixture.error),
            "中科接受了超出机械限位的指定角");

    auto begin = transport.outgoing.size();
    require(driver.apply(point_command(0.0, 0.0), now + 5ms, fixture.error), "中科拒绝左上边界点选锁定");
    require_zhongke_command(transport, begin, 0x0D, -960, -540, "中科左上边界点选锁定帧错误");
    begin = transport.outgoing.size();
    require(driver.apply(point_command(0.5, 0.5), now + 6ms, fixture.error), "中科拒绝中心点选锁定");
    require_zhongke_command(transport, begin, 0x0D, 0, 0, "中科中心点选锁定帧错误");
    begin = transport.outgoing.size();
    require(driver.apply(point_command(1.0, 1.0), now + 7ms, fixture.error), "中科拒绝右下边界点选锁定");
    require_zhongke_command(transport, begin, 0x0D, 959, 539, "中科右下边界点选锁定帧错误");
    const auto valid_size = transport.outgoing.size();
    require(!driver.apply(point_command(1.01, 0.5), now + 8ms, fixture.error) &&
                transport.outgoing.size() == valid_size,
            "中科接受越界点选坐标或发送了控制帧");
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::UnlockTarget}, now + 9ms, fixture.error), "中科拒绝取消锁定");
    require_zhongke_command(transport, begin, 0x0E, 0, 0, "中科取消锁定帧错误");
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::EnableDetection}, now + 10ms, fixture.error),
            "中科拒绝开启目标检测");
    require_zhongke_command(transport, begin, 0x07, 0, 0, "中科开启目标检测帧错误");
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableDetection}, now + 11ms, fixture.error),
            "中科拒绝关闭目标检测");
    require_zhongke_command(transport, begin, 0x08, 0, 0, "中科关闭目标检测帧错误");
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::EnableElectricLock}, now + 12ms, fixture.error),
            "中科拒绝打开电锁");
    require_zhongke_command(transport, begin, 0x30, 0, 0, "中科打开电锁帧错误");
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableElectricLock}, now + 13ms, fixture.error),
            "中科拒绝关闭电锁");
    require_zhongke_command(transport, begin, 0x31, 0, 0, "中科关闭电锁帧错误");

    const auto apply_auto_lock = [&](Clock::time_point at) {
        const auto offset = transport.outgoing.size();
        require(driver.apply(PodCommand{PodCommandType::AutoLockTarget}, at, fixture.error), "中科拒绝自动锁定");
        require(transport.outgoing.size() == offset + 2, "中科自动锁定控制帧数量错误");
        require_zhongke_command_at(transport, offset, 0x07, 0, 0, "中科自动锁定未先开启检测");
        require_zhongke_command_at(transport, offset + 1, 0x0F, 0, 0, "中科自动锁定帧错误");
    };

    apply_auto_lock(now + 14ms);
    begin = transport.outgoing.size();
    const PodCommand auto_rate{PodCommandType::SetRate, 5, -5};
    require(driver.apply(auto_rate, now + 15ms, fixture.error), "中科自动锁定后拒绝连续速度");
    require(transport.outgoing.size() == begin + 2, "中科连续速度首次退出自动锁定帧数量错误");
    require_zhongke_command_at(transport, begin, 0x0E, 0, 0, "中科连续速度前未退出自动锁定");
    require_zhongke_command_at(transport, begin + 1, 0x24, -50, 50, "中科退出自动锁定后速度帧错误");
    begin = transport.outgoing.size();
    require(driver.apply(auto_rate, now + 16ms, fixture.error) && transport.outgoing.size() == begin + 1,
            "中科连续速度重复退出自动锁定");
    require_zhongke_command_at(transport, begin, 0x24, -50, 50, "中科连续速度帧错误");

    apply_auto_lock(now + 17ms);
    begin = transport.outgoing.size();
    require(driver.apply(point_command(0.5, 0.5), now + 18ms, fixture.error), "中科自动锁定后拒绝人工点选");
    require(transport.outgoing.size() == begin + 2, "中科人工点选退出自动锁定帧数量错误");
    require_zhongke_command_at(transport, begin, 0x0E, 0, 0, "中科人工点选前未退出自动锁定");
    require_zhongke_command_at(transport, begin + 1, 0x0D, 0, 0, "中科人工点选帧错误");

    apply_auto_lock(now + 19ms);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableDetection}, now + 20ms, fixture.error),
            "中科自动锁定后拒绝关闭检测");
    require(transport.outgoing.size() == begin + 2, "中科关闭检测退出自动锁定帧数量错误");
    require_zhongke_command_at(transport, begin, 0x0E, 0, 0, "中科关闭检测前未退出自动锁定");
    require_zhongke_command_at(transport, begin + 1, 0x08, 0, 0, "中科关闭检测帧错误");

    apply_auto_lock(now + 21ms);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::EnableElectricLock}, now + 22ms, fixture.error),
            "中科自动锁定后拒绝打开电锁");
    require(transport.outgoing.size() == begin + 2, "中科打开电锁退出自动锁定帧数量错误");
    require_zhongke_command_at(transport, begin, 0x0E, 0, 0, "中科打开电锁前未退出自动锁定");
    require_zhongke_command_at(transport, begin + 1, 0x30, 0, 0, "中科打开电锁帧错误");

    apply_auto_lock(now + 23ms);
    begin = transport.outgoing.size();
    require(driver.apply_task_angles(15.5, -12.25, now + 24ms, fixture.error), "中科自动锁定后拒绝任务角度控制");
    require(transport.outgoing.size() == begin + 1, "中科任务角度控制不应退出自动锁定");
    require_zhongke_command_at(transport, begin, 0x26, 1550, -1225, "中科任务角度控制帧错误");
    begin = transport.outgoing.size();
    PodCommand manual_angles{PodCommandType::SetAngles};
    manual_angles.yaw_deg = 6.0;
    manual_angles.pitch_deg = -3.0;
    require(driver.apply(manual_angles, now + 25ms, fixture.error), "中科自动锁定后拒绝人工指定角度");
    require(transport.outgoing.size() == begin + 2, "中科人工指定角度退出自动锁定帧数量错误");
    require_zhongke_command_at(transport, begin, 0x0E, 0, 0, "中科人工指定角度前未退出自动锁定");
    require_zhongke_command_at(transport, begin + 1, 0x26, 600, -300, "中科退出自动锁定后人工指定角度帧错误");

    apply_auto_lock(now + 26ms);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::UnlockTarget}, now + 27ms, fixture.error),
            "中科自动锁定后拒绝取消锁定");
    require_zhongke_command(transport, begin, 0x0E, 0, 0, "中科取消自动锁定帧错误");

    require(!driver.apply(PodCommand{PodCommandType::ZeroPitch}, now + 1001ms, fixture.error), "中科使用过期遥测归零");
    require(driver.apply(PodCommand{PodCommandType::SetRate}, now + 1002ms, fixture.error) &&
                transport.outgoing.back()[2] == 0x24 && transport.outgoing.back()[3] == 0 &&
                transport.outgoing.back()[4] == 0 && transport.outgoing.back()[5] == 0 && transport.outgoing.back()[6] == 0,
            "中科遥测过期时无法发送零速");
}

void test_jielian() {
    DriverFixture fixture("jielian_a2416a");
    auto& transport = *fixture.transport;
    const auto now = fixture.now;
    auto frame = aisheng_telemetry(false);
    frame[28] = 4;
    frame[40] = 4;
    frame[4] |= 0x01;
    frame[27] = 1;
    frame[76] = 3 | (3 << 2);  // 变倍 4×，自动锁定模式
    seal(frame, 3);
    transport.incoming.push_back(frame);
    const auto telemetry = fixture.driver->tick(now);
    require(telemetry && !fixture.driver->can_move() && telemetry->fields.count("俯仰角（°）") == 0 &&
                telemetry->fields.count("偏航角（°）") == 0 &&
                std::get<std::int64_t>(telemetry->fields.at("有效目标数")) == 2 &&
                std::get<std::int64_t>(telemetry->fields.at("变倍（×）")) == 4 &&
                std::get<std::string>(telemetry->fields.at("导引头模式")) == "自动锁定" &&
                telemetry->auto_lock_enabled == true && telemetry->tracking_valid,
            "捷联机械角、目标状态或变倍解码错误");
    require(!fixture.driver->apply(PodCommand{PodCommandType::SetRate, 1, 1}, now, fixture.error) &&
                transport.outgoing.size() == 1 && transport.outgoing.back()[3] == 0,
            "捷联机械指令被转发");

    auto begin = transport.outgoing.size();
    require(fixture.driver->apply(point_command(0.5, 0.5), now + 1ms, fixture.error), "捷联拒绝点选锁定");
    require_aisheng_burst(transport, begin, 0xB7, 960, 540, "捷联点选锁定坐标或三连发错误");
    begin = transport.outgoing.size();
    require(fixture.driver->apply(PodCommand{PodCommandType::UnlockTarget}, now + 2ms, fixture.error),
            "捷联拒绝取消锁定");
    require(transport.outgoing.size() == begin + 6, "捷联取消锁定控制帧数量错误");
    require_aisheng_burst_at(transport, begin, 0xF5, 0, 0, "捷联取消锁定前未退出自动锁定");
    require_aisheng_burst_at(transport, begin + 3, 0x8E, 0, 0, "捷联取消锁定三连发错误");
    begin = transport.outgoing.size();
    require(fixture.driver->apply(PodCommand{PodCommandType::EnableDetection}, now + 3ms, fixture.error),
            "捷联拒绝开启目标检测");
    require_aisheng_burst(transport, begin, 0x3F, 0, 0, "捷联开启目标检测三连发错误");
    begin = transport.outgoing.size();
    require(fixture.driver->apply(PodCommand{PodCommandType::DisableDetection}, now + 4ms, fixture.error),
            "捷联拒绝关闭目标检测");
    require_aisheng_burst(transport, begin, 0xF3, 0, 0, "捷联关闭目标检测三连发错误");

    const auto apply_auto_lock = [&](Clock::time_point at) {
        const auto offset = transport.outgoing.size();
        require(fixture.driver->apply(PodCommand{PodCommandType::AutoLockTarget}, at, fixture.error),
                "捷联拒绝自动锁定");
        require(transport.outgoing.size() == offset + 6, "捷联自动锁定控制帧数量错误");
        require_aisheng_burst_at(transport, offset, 0x3F, 0, 0, "捷联自动锁定未先开启检测");
        require_aisheng_burst_at(transport, offset + 3, 0x5F, 0, 0, "捷联自动锁定帧错误");
    };

    apply_auto_lock(now + 5ms);
    begin = transport.outgoing.size();
    require(fixture.driver->apply(point_command(0.5, 0.5), now + 6ms, fixture.error),
            "捷联自动锁定后拒绝人工点选");
    require(transport.outgoing.size() == begin + 6, "捷联人工点选退出自动锁定帧数量错误");
    require_aisheng_burst_at(transport, begin, 0xF5, 0, 0, "捷联人工点选前未退出自动锁定");
    require_aisheng_burst_at(transport, begin + 3, 0xB7, 960, 540, "捷联人工点选帧错误");

    apply_auto_lock(now + 7ms);
    begin = transport.outgoing.size();
    require(fixture.driver->apply(PodCommand{PodCommandType::DisableDetection}, now + 8ms, fixture.error),
            "捷联自动锁定后拒绝关闭检测");
    require(transport.outgoing.size() == begin + 6, "捷联关闭检测退出自动锁定帧数量错误");
    require_aisheng_burst_at(transport, begin, 0xF5, 0, 0, "捷联关闭检测前未退出自动锁定");
    require_aisheng_burst_at(transport, begin + 3, 0xF3, 0, 0, "捷联关闭检测帧错误");

    apply_auto_lock(now + 9ms);
    begin = transport.outgoing.size();
    require(!fixture.driver->apply(PodCommand{PodCommandType::EnableElectricLock}, now + 10ms, fixture.error) &&
                fixture.error == "捷联 A2416A 不支持电锁控制",
            "捷联错误接受电锁控制");
    require_aisheng_burst(transport, begin, 0xF5, 0, 0, "捷联拒绝电锁前未退出自动锁定");

    apply_auto_lock(now + 11ms);
    begin = transport.outgoing.size();
    require(fixture.driver->apply(PodCommand{PodCommandType::UnlockTarget}, now + 12ms, fixture.error),
            "捷联自动锁定后拒绝取消锁定");
    require(transport.outgoing.size() == begin + 6, "捷联取消自动锁定帧数量错误");
    require_aisheng_burst_at(transport, begin, 0xF5, 0, 0, "捷联取消锁定前未退出自动锁定");
    require_aisheng_burst_at(transport, begin + 3, 0x8E, 0, 0, "捷联取消跟踪帧错误");

    const auto supported_size = transport.outgoing.size();
    require(!fixture.driver->apply(PodCommand{PodCommandType::EnableElectricLock}, now + 13ms, fixture.error) &&
                fixture.error == "捷联 A2416A 不支持电锁控制" && transport.outgoing.size() == supported_size,
            "捷联接受电锁控制或发送了控制帧");
    require(!fixture.driver->apply(point_command(0.5, 0.5), now + 1001ms, fixture.error) &&
                fixture.error == "吊舱遥测未就绪" && transport.outgoing.size() == supported_size,
            "捷联在遥测过期后接受了点选锁定");
}

void require_valid_frames_are_forwarded(const char* model, PodFrame first, PodFrame second) {
    DriverFixture fixture(model, true);
    auto invalid = first;
    ++invalid.back();
    fixture.transport->incoming.push_back(invalid);
    fixture.transport->incoming.push_back(first);
    fixture.transport->incoming.push_back(second);

    require(fixture.driver->tick(fixture.now).has_value(), "同一轮有效状态帧未完成解码");
    require(fixture.forwarder->frames == std::vector<PodFrame>({first, second}),
            "未逐帧原样转发有效状态帧或错误转发了坏帧");
    fixture.driver->stop();
    require(fixture.forwarder->stopped, "驱动停止时未停止状态帧转发器");
}

void test_valid_frames_are_forwarded() {
    require_valid_frames_are_forwarded("aisheng_asd2", aisheng_telemetry(true), aisheng_telemetry(false));
    require_valid_frames_are_forwarded("jielian_a2416a", aisheng_telemetry(true), aisheng_telemetry(false));
    auto zhongke_first = zhongke_telemetry();
    auto zhongke_second = zhongke_first;
    zhongke_second[4] = 30;
    seal(zhongke_second, 0);
    require_valid_frames_are_forwarded("zhongke_d80", std::move(zhongke_first), std::move(zhongke_second));
}

struct LocalIpv4 {
    in_addr address{};
    std::string text;
};

LocalIpv4 local_ipv4() {
    ifaddrs* interfaces = nullptr;
    require(::getifaddrs(&interfaces) == 0, "无法枚举测试机 IPv4 地址");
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
    require(!result.text.empty(), "测试机没有可用的非回环 IPv4 地址");
    return result;
}

class LocalSocket {
   public:
    explicit LocalSocket(in_addr local_address) : fd(::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)) {
        require(fd >= 0, "创建测试 UDP socket 失败");
        address.sin_family = AF_INET;
        address.sin_addr = local_address;
        require(::bind(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0,
                "绑定测试 UDP socket 失败");
        socklen_t length = sizeof(address);
        require(::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &length) == 0, "读取测试端口失败");
    }
    ~LocalSocket() { ::close(fd); }
    LocalSocket(const LocalSocket&) = delete;
    LocalSocket& operator=(const LocalSocket&) = delete;

    int fd;
    sockaddr_in address{};
};

void test_udp() {
    std::string error;
    require(!make_pod_transport("udp://localhost:8001", "", error) && error == "pod_local_ip 未配置",
            "接受了缺失的 pod_local_ip");
    require(!make_pod_transport("udp://localhost:8001", "invalid", error) &&
                error == "pod_local_ip 不是有效的单播 IPv4 地址: invalid" &&
                !make_pod_transport("udp://localhost:8001", "0.1.2.3", error) &&
                !make_pod_transport("udp://localhost:8001", "127.0.0.1", error) &&
                !make_pod_transport("udp://localhost:8001", "224.0.0.1", error) &&
                !make_pod_transport("udp://localhost:8001", "255.255.255.255", error),
            "接受了非法的 pod_local_ip");
    const auto local = local_ipv4();
    require(!make_pod_transport("udp://localhost:65536", local.text, error) &&
                !make_pod_transport("udp://:8001", local.text, error) &&
                !make_pod_transport("serial:///dev/ttyS0:115200", local.text, error),
            "接受了非法或当前不支持的 pod_control_url");
    LocalSocket gateway(local.address);
    LocalSocket wrong_peer(local.address);
    auto transport = make_pod_transport(
        "udp://" + local.text + ":" + std::to_string(ntohs(gateway.address.sin_port)), local.text, error);
    require(transport && transport->start(error) && transport->send({0x42}, error), "测试 UDP 发送失败");
    pollfd readable{gateway.fd, POLLIN, 0};
    require(::poll(&readable, 1, 500) == 1, "测试网关未收到帧");
    sockaddr_in peer{};
    socklen_t peer_size = sizeof(peer);
    std::uint8_t byte = 0;
    require(::recvfrom(gateway.fd, &byte, 1, 0, reinterpret_cast<sockaddr*>(&peer), &peer_size) == 1 && byte == 0x42,
            "测试网关收到了错误的内容");
    require(peer.sin_addr.s_addr == local.address.s_addr, "UDP 未绑定配置的 pod_local_ip");
    byte = 0xCC;
    require(::sendto(wrong_peer.fd, &byte, 1, 0, reinterpret_cast<const sockaddr*>(&peer), peer_size) == 1,
            "测试错误对端发送失败");
    byte = 0xDD;
    require(::sendto(gateway.fd, &byte, 1, 0, reinterpret_cast<const sockaddr*>(&peer), peer_size) == 1,
            "测试配置对端发送失败");
    PodFrame reply;
    const auto deadline = Clock::now() + 500ms;
    while (!transport->receive(reply) && Clock::now() < deadline) {
        std::this_thread::sleep_for(2ms);
    }
    require(reply == PodFrame{0xDD}, "UDP 未使用同一源端口收发或未过滤错误对端");
    require(!transport->receive(reply), "UDP 接收了错误对端的数据报");

    auto unavailable = make_pod_transport(
        "udp://" + local.text + ":" + std::to_string(ntohs(gateway.address.sin_port)), "192.0.2.1", error);
    require(unavailable && !unavailable->start(error) &&
                error.find("绑定吊舱 UDP 本地地址失败") == 0,
            "未报告 pod_local_ip 尚未配置在本机");
}

}  // namespace

int main() {
    test_aisheng();
    test_aisheng_discrete_commands();
    test_aisheng_auto_lock();
    test_zhongke();
    test_jielian();
    test_repeat_send_failure();
    test_valid_frames_are_forwarded();
    test_udp();
    return 0;
}
