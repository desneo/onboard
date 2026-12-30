#include "camera/pod_driver.h"
#include "camera/pod_frame_forwarder.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using namespace std::chrono_literals;
using plane::camera::load_pod_motion_limits_from_ini;
using plane::camera::make_pod_driver;
using plane::camera::make_pod_transport;
using plane::camera::PodDriver;
using plane::camera::PodFrame;
using plane::camera::PodFrameForwarder;
using plane::camera::PodMotionLimits;
using plane::camera::PodTransport;
using plane::common::PodCommand;
using plane::common::PodCommandType;
using Clock = std::chrono::steady_clock;

std::optional<PodMotionLimits> default_test_limits(std::string_view model) {
    if (model == "aisheng-d75") {
        return PodMotionLimits{-60.0, 60.0, -80.0, 30.0, 60.0, 60.0};
    }
    if (model == "aisheng-d65") {
        return PodMotionLimits{-110.0, 110.0, -85.0, 25.0, 60.0, 60.0};
    }
    if (model == "zhongke_d80") {
        return PodMotionLimits{-90.0, 90.0, -90.0, 30.0, 20.0, 20.0};
    }
    return std::nullopt;
}

void require(bool condition, const char* detail) {
    if (!condition) {
        std::cerr << detail << '\n';
        std::exit(1);
    }
}

class MemoryTransport final : public PodTransport {
   public:
    bool is_stream() const override { return stream; }
    bool start(std::string&) override { return true; }
    bool consume_stream_reset() override {
        const bool reset = stream_reset;
        stream_reset = false;
        return reset;
    }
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

    bool stream = false;
    bool stream_reset = false;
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
    explicit DriverFixture(const char* model, bool enable_forwarding = false,
                           std::optional<PodMotionLimits> custom_limits = std::nullopt) {
        auto memory = std::make_unique<MemoryTransport>();
        transport = memory.get();
        std::unique_ptr<MemoryForwarder> forwarding;
        if (enable_forwarding) {
            forwarding = std::make_unique<MemoryForwarder>();
            forwarder = forwarding.get();
        }
        driver = make_pod_driver(model, std::move(memory), error, std::move(forwarding),
                                 custom_limits ? custom_limits : default_test_limits(model));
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

PodFrame aisheng_telemetry(bool locked, unsigned mode = 0, int target_count = 0, unsigned lens = 1,
                           int servo_override = -1) {
    PodFrame frame(104, 0);
    frame[0] = 0x55;
    frame[1] = 0xAA;
    frame[2] = 0x68;
    frame[3] = 1;
    frame[4] = static_cast<std::uint8_t>((lens & 0x03) << 3);
    frame[5] = 0x50;
    frame[6] = 0xFB;  // -12.00°
    frame[7] = 0xBC;
    frame[8] = 0x02;  // +7.00°
    frame[13] = 0xBB;
    frame[14] = 0xFE;  // -3.25°/s
    frame[15] = 0xC2;
    frame[16] = 0x01;  // +4.50°/s
    const unsigned servo = servo_override >= 0 ? static_cast<unsigned>(servo_override) : (locked ? 1U : 4U);
    frame[26] = static_cast<std::uint8_t>((servo & 0x07) << 5);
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

void require_aisheng_command_at(const MemoryTransport& transport, std::size_t begin, std::uint8_t command,
                                std::uint16_t parameter1, std::uint16_t parameter2, const char* detail) {
    require(transport.outgoing.size() >= begin + 1, detail);
    const auto& frame = transport.outgoing[begin];
    require(frame.size() == 45 && frame[0] == 0xAA && frame[1] == 0x55 && frame[2] == 0x2D && frame[3] == command &&
                frame[4] == static_cast<std::uint8_t>(parameter1) &&
                frame[5] == static_cast<std::uint8_t>(parameter1 >> 8) &&
                frame[6] == static_cast<std::uint8_t>(parameter2) &&
                frame[7] == static_cast<std::uint8_t>(parameter2 >> 8) && frame.back() == frame_checksum(frame, 3),
            detail);
}

void require_aisheng_command(const MemoryTransport& transport, std::size_t begin, std::uint8_t command,
                             std::uint16_t parameter1, std::uint16_t parameter2, const char* detail) {
    require(transport.outgoing.size() == begin + 1, detail);
    require_aisheng_command_at(transport, begin, command, parameter1, parameter2, detail);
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
    DriverFixture fixture("aisheng-d75");
    auto& driver = *fixture.driver;
    auto& transport = *fixture.transport;
    auto now = fixture.now;
    require(driver.seeker_type() == plane::common::SeekerType::TwoAxisGimbal && driver.can_move(),
            "艾晟未报告两轴导引头类型或机械转动能力");
    require(!driver.apply(PodCommand{PodCommandType::ZeroPitch}, now, fixture.error), "艾晟接受无遥测归零");

    auto bad_frame = aisheng_telemetry(true);
    ++bad_frame.back();
    transport.incoming.push_back(bad_frame);
    require(!driver.tick(now), "艾晟接收校验和错误的帧");
    require(transport.outgoing.empty(), "艾晟 TCP 模式不应主动发送 0x00 心跳");

    auto wide_with_legacy_bit = aisheng_telemetry(true, 0, 0, /*lens=*/1);
    wide_with_legacy_bit[76] |= 0x10;  // 废弃的仿真扩展位，不应覆盖 work_state bit4~3
    seal(wide_with_legacy_bit, 3);
    transport.incoming.push_back(wide_with_legacy_bit);
    const auto telemetry = driver.tick(now + 10ms);
    require(telemetry && std::get<double>(telemetry->fields.at("俯仰角（°）")) == -12.0 &&
                std::get<double>(telemetry->fields.at("偏航角（°）")) == 7.0 &&
                telemetry->gimbal && telemetry->gimbal->pitch_deg == -12.0 &&
                telemetry->gimbal->yaw_deg == 7.0 && telemetry->gimbal->pitch_rate_deg_s == -3.25 &&
                telemetry->gimbal->yaw_rate_deg_s == 4.5 &&
                std::get<std::string>(telemetry->fields.at("活动镜头")) == "广角" &&
                std::get<std::string>(telemetry->fields.at("伺服状态")) == "电锁" &&
                telemetry->fields.count("目标类型") == 0,
            "艾晟机械角、镜头或电锁解码错误");

    transport.incoming.push_back(aisheng_telemetry(false, 0, 0, /*lens=*/2, /*servo_override=*/5));
    const auto follow_sample = driver.tick(now + 11ms);
    require(follow_sample && std::get<std::string>(follow_sample->fields.at("活动镜头")) == "长焦" &&
                std::get<std::string>(follow_sample->fields.at("伺服状态")) == "随动",
            "艾晟长焦镜头或随动伺服状态解码错误");
    {
        auto tracking_frame = aisheng_telemetry(false, 0, 0, /*lens=*/1, /*servo_override=*/6);
        tracking_frame[4] |= 0x01;
        const auto raw_pitch_mis = static_cast<std::uint16_t>(static_cast<std::int16_t>(-125));
        const auto raw_yaw_mis = static_cast<std::uint16_t>(static_cast<std::int16_t>(235));
        tracking_frame[17] = static_cast<std::uint8_t>(raw_pitch_mis & 0xFF);
        tracking_frame[18] = static_cast<std::uint8_t>((raw_pitch_mis >> 8) & 0xFF);
        tracking_frame[19] = static_cast<std::uint8_t>(raw_yaw_mis & 0xFF);
        tracking_frame[20] = static_cast<std::uint8_t>((raw_yaw_mis >> 8) & 0xFF);
        seal(tracking_frame, 3);
        transport.incoming.push_back(tracking_frame);
        const auto fast_sample = driver.tick(now + 11ms, /*include_fields=*/false);
        require(fast_sample && fast_sample->tracking_valid && fast_sample->pitch_misalignment_deg == -1.25 &&
                    fast_sample->yaw_misalignment_deg == 2.35,
                "艾晟 D75 快速解码失调角错误");
    }
    {
        auto los_frame = aisheng_telemetry(false, 0, 0, /*lens=*/1, /*servo_override=*/6);
        los_frame[4] |= 0x01;
        // 模拟实机陀螺仪字节为空（0），同时写入字节 22..25 惯性视线角速度（-2.15°/s, +6.40°/s）。
        los_frame[13] = 0;
        los_frame[14] = 0;
        los_frame[15] = 0;
        los_frame[16] = 0;
        const auto raw_pitch_los = static_cast<std::uint16_t>(static_cast<std::int16_t>(-215));
        const auto raw_yaw_los = static_cast<std::uint16_t>(static_cast<std::int16_t>(640));
        los_frame[22] = static_cast<std::uint8_t>(raw_pitch_los & 0xFF);
        los_frame[23] = static_cast<std::uint8_t>((raw_pitch_los >> 8) & 0xFF);
        los_frame[24] = static_cast<std::uint8_t>(raw_yaw_los & 0xFF);
        los_frame[25] = static_cast<std::uint8_t>((raw_yaw_los >> 8) & 0xFF);
        seal(los_frame, 3);
        transport.incoming.push_back(los_frame);
        const auto full_sample = driver.tick(now + 11500us);
        require(full_sample && full_sample->gimbal && full_sample->gimbal->pitch_rate_deg_s == 0.0 &&
                    full_sample->gimbal->yaw_rate_deg_s == 0.0 && full_sample->gimbal->los_pitch_rate_deg_s &&
                    full_sample->gimbal->los_yaw_rate_deg_s &&
                    *full_sample->gimbal->los_pitch_rate_deg_s == -2.15 &&
                    *full_sample->gimbal->los_yaw_rate_deg_s == 6.40 &&
                    std::get<double>(full_sample->fields.at("俯仰视线角速度（°/s）")) == -2.15 &&
                    std::get<double>(full_sample->fields.at("偏航视线角速度（°/s）")) == 6.40,
                "艾晟视线角速度完整解码错误");
        transport.incoming.push_back(los_frame);
        const auto fast_los = driver.tick(now + 11600us, /*include_fields=*/false);
        require(fast_los && fast_los->gimbal && fast_los->gimbal->los_pitch_rate_deg_s &&
                    fast_los->gimbal->los_yaw_rate_deg_s && *fast_los->gimbal->los_pitch_rate_deg_s == -2.15 &&
                    *fast_los->gimbal->los_yaw_rate_deg_s == 6.40,
                "艾晟视线角速度快速解码错误");
    }
    const PodCommand follow_angles{PodCommandType::SetAngles, 0.0, 0.0, 10.0, -5.0};
    require(driver.apply(follow_angles, now + 12ms, fixture.error), "艾晟随动状态下拒绝角度控制");
    require_aisheng_command(transport, 0, 0x90, static_cast<std::uint16_t>(static_cast<std::int16_t>(-500)), 1000,
                            "艾晟随动状态下角度帧编码错误");

    const char* servo_names[] = {"归中电锁", "电锁", "收藏电锁", "地理跟踪", "自稳", "随动", "跟踪", "未知"};
    for (int servo = 0; servo < 8; ++servo) {
        transport.incoming.push_back(aisheng_telemetry(false, 0, 0, 1, servo));
        const auto sample = driver.tick(now + std::chrono::milliseconds(15 + servo));
        require(sample && std::get<std::string>(sample->fields.at("伺服状态")) == servo_names[servo],
                "艾晟 7 态伺服枚举解码错误");
    }

    // 归中电锁（0）属于锁定态，运动前需先解除电锁，等待自检结束且满 >=250ms 解锁稳定期后再发送运动帧
    transport.incoming.push_back(aisheng_telemetry(true, 0, 0, 1, 0));
    driver.tick(now + 100ms);
    auto begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::ZeroPitch}, now + 101ms, fixture.error),
            "艾晟未在归中电锁态排队俯仰归零");
    require_aisheng_command(transport, begin, 0x9E, 0, 0, "艾晟运动前解除电锁未发送单帧 0x9E");
    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 120ms);
    require(transport.outgoing.size() == begin + 1, "艾晟在确认解锁之前发送了运动指令");
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 250ms);
    require(transport.outgoing.size() == begin + 1, "艾晟未满足 >=250ms 解锁稳定期即提前发送了运动指令");
    auto self_checking = aisheng_telemetry(false);
    self_checking[3] = 3;
    seal(self_checking, 3);
    transport.incoming.push_back(self_checking);
    driver.tick(now + 351ms);
    require(transport.outgoing.size() == begin + 1, "艾晟在解锁过渡自检中(frame[3]==3)时提前发送了运动指令");
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 360ms);
    require_aisheng_command(transport, begin + 1, 0x90, 0x02BC, 0, "艾晟俯仰归零未保持偏航角");

    // 0xB1 按 0.1 °/s 比例尺编码并限幅在 [-100, +100]
    const PodCommand rate_exact{PodCommandType::SetRate, -6.0, 5.0};
    begin = transport.outgoing.size();
    require(driver.apply(rate_exact, now + 420ms, fixture.error), "艾晟拒绝精确比例尺双轴速度");
    const auto& exact_speed = transport.outgoing.back();
    require(transport.outgoing.size() == begin + 1 && exact_speed[3] == 0xB1 && exact_speed[4] == 50 &&
                exact_speed[5] == 0 && exact_speed[6] == 0xC4 && exact_speed[7] == 0xFF,
            "艾晟双轴速度 0.1°/s 比例尺或字节序错误");

    const PodCommand rate{PodCommandType::SetRate, -60, 30};
    begin = transport.outgoing.size();
    require(driver.apply(rate, now + 485ms, fixture.error), "艾晟拒绝饱和双轴速度");
    const auto& speed = transport.outgoing.back();
    require(transport.outgoing.size() == begin + 1 && speed[3] == 0xB1 && speed[4] == 100 && speed[5] == 0 &&
                speed[6] == 0x9C && speed[7] == 0xFF,
            "艾晟双轴速度协议范围 [-100, +100] 限幅或符号错误");

    // 短间隔（20ms）松手双零：不得在 <65ms 内贴包发出，须按 >=65ms 间隔连发 3 帧 0xB1(0,0) 确保实机可靠停车
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::SetRate}, now + 505ms, fixture.error), "艾晟拒绝短间隔松手零速");
    require(transport.outgoing.size() == begin && driver.has_pending_commands(),
            "艾晟短间隔松手零速未遵守 >=65ms 节拍即贴包发出");
    driver.tick(now + 545ms);
    require(transport.outgoing.size() == begin, "艾晟短间隔松手零速未满 65ms 提前发出");
    driver.tick(now + 550ms);
    require_aisheng_command(transport, begin, 0xB1, 0, 0, "艾晟短间隔松手零速第 1 帧未在 65ms 发出");
    require(driver.has_pending_commands(), "艾晟松手零速未继续保留后续冗余确认帧");
    driver.tick(now + 615ms);
    require_aisheng_command(transport, begin + 1, 0xB1, 0, 0, "艾晟短间隔松手零速第 2 帧未按 65ms 间隔发出");
    driver.tick(now + 680ms);
    require_aisheng_command(transport, begin + 2, 0xB1, 0, 0, "艾晟短间隔松手零速第 3 帧未按 65ms 间隔发出");
    require(!driver.has_pending_commands(), "艾晟短间隔松手零速 3 帧发完后队列未清空");

    // SetRate 发出后 20ms 内切换离散 SetAngles：同样须遵守 >=65ms 0xB1 后间隔
    begin = transport.outgoing.size();
    require(driver.apply(rate_exact, now + 750ms, fixture.error), "艾晟拒绝切换测试速度");
    require(transport.outgoing.size() == begin + 1, "艾晟切换测试首帧速度未立即发出");
    require(driver.apply(follow_angles, now + 770ms, fixture.error), "艾晟拒绝速度冷却期内切换角度指令");
    require(transport.outgoing.size() == begin + 1 && driver.has_pending_commands(),
            "艾晟在 0xB1 发出后 <65ms 内贴包发送了 0x90");
    driver.tick(now + 815ms);
    require_aisheng_command(transport, begin + 1, 0x90, static_cast<std::uint16_t>(static_cast<std::int16_t>(-500)),
                            1000, "艾晟在 0xB1 冷却期满后未准时发出切换角度指令");

    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 880ms);
    require(driver.apply(rate, now + 890ms, fixture.error), "艾晟拒绝排队速度");
    require(driver.apply(PodCommand{PodCommandType::SetRate}, now + 950ms, fixture.error), "艾晟拒绝零速");
    const auto stopped_size = transport.outgoing.size();
    require(transport.outgoing.back()[3] == 0xB1 && transport.outgoing.back()[4] == 0 &&
                transport.outgoing.back()[6] == 0,
            "艾晟松手未发送零速");
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 1220ms);
    require(transport.outgoing.size() == stopped_size, "艾晟松手后执行了延迟速度指令");

    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 1300ms);
    require(driver.apply(PodCommand{PodCommandType::ZeroYaw}, now + 1320ms, fixture.error), "艾晟拒绝排队归零");
    const auto before_timeout_size = transport.outgoing.size();
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 2400ms);
    require(transport.outgoing.size() == before_timeout_size, "艾晟遥测断流恢复后执行了延迟归零");

    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 2500ms);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::ZeroYaw}, now + 2510ms, fixture.error),
            "艾晟未请求解除电锁");
    require_aisheng_command(transport, begin, 0x9E, 0, 0, "艾晟未发送单帧解除电锁");
    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 2710ms);
    require(transport.outgoing.size() == begin + 1, "艾晟在 200ms 过渡期内过早抢发了重试 0x9E");
    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 2860ms);
    require_aisheng_command(transport, begin + 1, 0x9E, 0, 0, "艾晟解除电锁重试未发送单帧 0x9E");
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 3110ms);
    require_aisheng_command(transport, begin + 2, 0x90, 0, static_cast<std::uint16_t>(static_cast<std::int16_t>(-1200)),
                            "艾晟重试解锁后未发送待执行偏航归零");

    transport.incoming.push_back(aisheng_telemetry(false, 0, 0, 1, /*servo_override=*/7));
    driver.tick(now + 3180ms);
    require(!driver.apply(rate, now + 3190ms, fixture.error), "艾晟在未知伺服状态(7)下接受了运动指令");
}

void test_aisheng_discrete_commands() {
    DriverFixture fixture("aisheng-d75");
    auto& driver = *fixture.driver;
    auto& transport = *fixture.transport;
    auto now = fixture.now;

    // 仅开启 0x3F 自主识别（autonomous=1, mode=2）：自动锁定必须为 false，自主识别为 true
    auto recog_only = aisheng_telemetry(true, 2, 2);
    recog_only[4] |= 0x01;
    recog_only[27] = 1;
    seal(recog_only, 3);
    transport.incoming.push_back(recog_only);
    const auto recog_telemetry = driver.tick(now);
    require(recog_telemetry && std::get<std::string>(recog_telemetry->fields.at("导引头模式")) == "自主识别" &&
                std::get<std::int64_t>(recog_telemetry->fields.at("有效目标数")) == 2 &&
                std::get<bool>(recog_telemetry->fields.at("自主识别已启用")) &&
                !std::get<bool>(recog_telemetry->fields.at("自动锁定已启用")) &&
                recog_telemetry->auto_lock_enabled == false && recog_telemetry->tracking_valid,
            "艾晟自主识别态不应误判为自动锁定已启用");

    // 导引头模式为 3（自动锁定）时自动锁定才为 true
    auto auto_locked = aisheng_telemetry(true, 3, 2);
    auto_locked[27] = 1;
    seal(auto_locked, 3);
    transport.incoming.push_back(auto_locked);
    const auto locked_telemetry = driver.tick(now + 10ms);
    require(locked_telemetry && std::get<std::string>(locked_telemetry->fields.at("导引头模式")) == "自动锁定" &&
                std::get<bool>(locked_telemetry->fields.at("自动锁定已启用")) &&
                std::get<bool>(locked_telemetry->fields.at("自主识别已启用")) &&
                locked_telemetry->auto_lock_enabled == true,
            "艾晟自动锁定模式解码错误");

    // 切回非自动锁定电锁遥测，进入电锁状态下点选锁定（0x9E -> 0xB7）验证。
    transport.incoming.push_back(aisheng_telemetry(true));
    require(driver.tick(now + 15ms).has_value(), "艾晟切回电锁非自动锁定遥测解码失败");

    auto begin = transport.outgoing.size();
    require(driver.apply(point_command(0.5, 0.5), now + 20ms, fixture.error), "艾晟电锁状态下拒绝点选锁定");
    require_aisheng_command(transport, begin, 0x9E, 0, 0, "艾晟点选锁定前未先发单帧 0x9E");
    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now + 80ms);
    require(transport.outgoing.size() == begin + 1, "艾晟在伺服未就绪时发送了点选锁定");
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 150ms);
    require(transport.outgoing.size() == begin + 1, "艾晟在解锁稳定期未满时提前发送了点选锁定");
    driver.tick(now + 270ms);
    require_aisheng_command(transport, begin + 1, 0xB7, 960, 540, "艾晟点选锁定中心坐标或单帧错误");

    now += 400ms;
    begin = transport.outgoing.size();
    require(driver.apply(point_command(0.0, 0.0), now, fixture.error), "艾晟拒绝左上边界点选锁定");
    require_aisheng_command(transport, begin, 0xB7, 0, 0, "艾晟左上边界坐标换算错误");
    now += 60ms;
    begin = transport.outgoing.size();
    require(driver.apply(point_command(1.0, 1.0), now, fixture.error), "艾晟拒绝右下边界点选锁定");
    require_aisheng_command(transport, begin, 0xB7, 1919, 1079, "艾晟右下边界坐标换算错误");

    const auto valid_size = transport.outgoing.size();
    require(!driver.apply(point_command(-0.01, 0.5), now + 60ms, fixture.error) &&
                !driver.apply(point_command(0.5, std::numeric_limits<double>::quiet_NaN()), now + 61ms, fixture.error) &&
                transport.outgoing.size() == valid_size,
            "艾晟接受非法点选坐标或发送了控制帧");

    now += 100ms;
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::UnlockTarget}, now, fixture.error), "艾晟拒绝取消锁定");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "艾晟取消锁定首帧未发 0xF5");
    require(driver.has_pending_commands(), "艾晟取消锁定未排队后续 0x8E");
    driver.tick(now + 40ms);
    require(transport.outgoing.size() == begin + 1, "艾晟取消锁定未遵守 >=50ms 离散帧间隔");
    driver.tick(now + 50ms);
    require_aisheng_command(transport, begin + 1, 0x8E, 0, 0, "艾晟取消锁定未按间隔发送 0x8E");
    require(!driver.has_pending_commands(), "艾晟取消锁定完成后仍残留待发指令");

    now += 120ms;
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::EnableDetection}, now, fixture.error), "艾晟拒绝开启目标检测");
    require_aisheng_command(transport, begin, 0x3F, 0, 0, "艾晟开启目标检测单帧错误");
    now += 60ms;
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableDetection}, now, fixture.error), "艾晟拒绝关闭目标检测");
    require_aisheng_command(transport, begin, 0xF3, 0, 0, "艾晟关闭目标检测单帧错误");
    now += 60ms;
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::EnableElectricLock}, now, fixture.error), "艾晟拒绝打开电锁");
    require_aisheng_command(transport, begin, 0xE9, 0, 0, "艾晟打开电锁单帧错误");
    now += 60ms;
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableElectricLock}, now, fixture.error), "艾晟拒绝关闭电锁");
    require_aisheng_command(transport, begin, 0x9E, 0, 0, "艾晟关闭电锁单帧错误");

    now += 100ms;
    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now);
    require(driver.apply(point_command(0.5, 0.5), now + 10ms, fixture.error), "艾晟拒绝排队点选锁定");
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::UnlockTarget}, now + 70ms, fixture.error),
            "艾晟拒绝用取消锁定清理待发点选命令");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "艾晟清理待发点选命令时未先发 0xF5");
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 120ms);
    require_aisheng_command(transport, begin + 1, 0x8E, 0, 0, "艾晟清理待发点选命令时未按间隔发 0x8E");
    const auto cancelled_size = transport.outgoing.size();
    driver.tick(now + 200ms);
    require(transport.outgoing.size() == cancelled_size, "艾晟取消锁定后仍发送了待发点选命令");

    const char* expected_modes[] = {"无", "背景锁定", "自主识别", "自动锁定"};
    for (unsigned mode = 0; mode < 4; ++mode) {
        transport.incoming.push_back(aisheng_telemetry(false, mode));
        const auto sample = driver.tick(now + std::chrono::milliseconds(220 + mode));
        require(sample && std::get<std::string>(sample->fields.at("导引头模式")) == expected_modes[mode],
                "艾晟导引头模式枚举解码错误");
    }
}

void test_aisheng_auto_lock() {
    DriverFixture fixture("aisheng-d75");
    auto& driver = *fixture.driver;
    auto& transport = *fixture.transport;
    auto now = fixture.now;

    // 电锁态下自动锁定：0x3F -> (>=50ms) -> 0x9E -> (未解锁不发 0x5F)，期间关闭检测可取消待发 0x5F
    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now);
    auto begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::AutoLockTarget}, now + 10ms, fixture.error),
            "艾晟拒绝等待解锁的自动锁定");
    require_aisheng_command(transport, begin, 0x3F, 0, 0, "艾晟电锁态自动锁定未先发 0x3F");
    driver.tick(now + 60ms);
    require_aisheng_command(transport, begin + 1, 0x9E, 0, 0, "艾晟电锁态自动锁定未按间隔发 0x9E");

    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableDetection}, now + 120ms, fixture.error),
            "艾晟拒绝用关闭检测覆盖待发自动锁定");
    require_aisheng_command(transport, begin, 0xF3, 0, 0, "艾晟关闭检测帧错误");
    const auto cancelled_size = transport.outgoing.size();
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 200ms);
    require(transport.outgoing.size() == cancelled_size, "艾晟关闭检测后仍发送待发自动锁定");

    const auto apply_auto_lock = [&](Clock::time_point& t) {
        t += 100ms;
        transport.incoming.push_back(aisheng_telemetry(false));
        driver.tick(t);
        const auto offset = transport.outgoing.size();
        require(driver.apply(PodCommand{PodCommandType::AutoLockTarget}, t, fixture.error), "艾晟拒绝自动锁定");
        require_aisheng_command(transport, offset, 0x3F, 0, 0, "艾晟自动锁定未先发单帧 0x3F");
        driver.tick(t + 40ms);
        require(transport.outgoing.size() == offset + 1, "艾晟 0x3F 与 0x5F 间隔不足 50ms");
        t += 50ms;
        driver.tick(t);
        require_aisheng_command(transport, offset + 1, 0x5F, 0, 0, "艾晟自动锁定未按间隔发单帧 0x5F");
    };

    now += 300ms;
    apply_auto_lock(now);
    now += 60ms;
    begin = transport.outgoing.size();
    const PodCommand rate{PodCommandType::SetRate, 6, -6};
    require(driver.apply(rate, now, fixture.error), "艾晟自动锁定后拒绝连续速度");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "艾晟连续速度前未先发 0xF5");
    driver.tick(now + 40ms);
    require(transport.outgoing.size() == begin + 1, "艾晟 0xF5 与首帧 0xB1 未保持 >=50ms 间隔");
    now += 50ms;
    driver.tick(now);
    require(transport.outgoing.size() == begin + 2 && transport.outgoing.back()[3] == 0xB1,
            "艾晟退出自动锁定后未发送连续速度");
    now += 10ms;
    begin = transport.outgoing.size();
    const PodCommand updated_rate{PodCommandType::SetRate, -8.0, 8.0};
    require(driver.apply(updated_rate, now, fixture.error) && transport.outgoing.size() == begin &&
                driver.has_pending_commands(),
            "艾晟连续速度在 65ms 冷却期内贴包发送或调用失败");
    now += 55ms;
    driver.tick(now);
    require_aisheng_command(transport, begin, 0xB1, 80, static_cast<std::uint16_t>(static_cast<std::int16_t>(-80)),
                            "艾晟连续速度重复退出自动锁定或未在 65ms 节拍发出最新速度");

    apply_auto_lock(now);
    now += 60ms;
    begin = transport.outgoing.size();
    require(driver.apply(point_command(0.5, 0.5), now, fixture.error), "艾晟自动锁定后拒绝人工点选");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "艾晟人工点选前未先发 0xF5");
    now += 50ms;
    driver.tick(now);
    require_aisheng_command(transport, begin + 1, 0xB7, 960, 540, "艾晟人工点选帧错误");

    apply_auto_lock(now);
    now += 60ms;
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableDetection}, now, fixture.error),
            "艾晟自动锁定后拒绝关闭检测");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "艾晟关闭检测前未先发 0xF5");
    now += 50ms;
    driver.tick(now);
    require_aisheng_command(transport, begin + 1, 0xF3, 0, 0, "艾晟关闭检测帧错误");

    apply_auto_lock(now);
    now += 60ms;
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::UnlockTarget}, now, fixture.error),
            "艾晟自动锁定后拒绝取消锁定");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "艾晟取消锁定前未先发 0xF5");
    now += 50ms;
    driver.tick(now);
    require_aisheng_command(transport, begin + 1, 0x8E, 0, 0, "艾晟取消跟踪帧错误");

    apply_auto_lock(now);
    now += 60ms;
    begin = transport.outgoing.size();
    require(driver.apply_task_angles(12.5, -8.25, now, fixture.error), "艾晟自动锁定后拒绝任务角度控制");
    require_aisheng_command(transport, begin, 0x90, 1250, static_cast<std::uint16_t>(static_cast<std::int16_t>(-825)),
                            "艾晟任务角度控制不应退出自动锁定，应直接发送 0x90");
    now += 60ms;
    begin = transport.outgoing.size();
    PodCommand manual_angles{PodCommandType::SetAngles};
    manual_angles.yaw_deg = 5.0;
    manual_angles.pitch_deg = -4.0;
    require(driver.apply(manual_angles, now, fixture.error), "艾晟自动锁定后拒绝人工指定角度");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "艾晟人工指定角度前未先发 0xF5");
    now += 50ms;
    driver.tick(now);
    require_aisheng_command(transport, begin + 1, 0x90, 500, static_cast<std::uint16_t>(static_cast<std::int16_t>(-400)),
                            "艾晟退出自动锁定后未发送人工指定角度");

    // 电锁态下自动锁定排队期间收到任务角度指令，不应覆盖待发 0x5F，且 0x5F 发送后任务角度在未跟踪时才继续下发。
    now += 300ms;
    transport.incoming.push_back(aisheng_telemetry(true));
    driver.tick(now);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::AutoLockTarget}, now + 10ms, fixture.error),
            "艾晟电锁态拒绝自动锁定");
    require_aisheng_command(transport, begin, 0x3F, 0, 0, "艾晟电锁态自动锁定未发 0x3F");
    require(driver.apply_task_angles(10.0, -5.0, now + 20ms, fixture.error), "艾晟电锁态任务角度调用失败");
    driver.tick(now + 60ms);
    require_aisheng_command(transport, begin + 1, 0x9E, 0, 0, "艾晟电锁态自动锁定未发 0x9E");
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 150ms);
    require(transport.outgoing.size() == begin + 2, "艾晟电锁态自动锁定在解锁稳定期未满前提前发送了 0x5F");
    transport.incoming.push_back(aisheng_telemetry(false));
    driver.tick(now + 310ms);
    require_aisheng_command(transport, begin + 2, 0x5F, 0, 0, "艾晟解锁后自动锁定 0x5F 被任务角度覆盖");
    driver.tick(now + 360ms);
    require_aisheng_command(transport, begin + 3, 0x90, 1000, static_cast<std::uint16_t>(static_cast<std::int16_t>(-500)),
                            "艾晟自动锁定发出后待发任务角度未继续发送");

    // 有效跟踪遥测到达时，自动清除尚在等待 50ms 间隔的任务角度
    now += 450ms;
    begin = transport.outgoing.size();
    require(driver.apply_task_angles(15.0, -6.0, now, fixture.error), "艾晟任务角度发送失败");
    require_aisheng_command(transport, begin, 0x90, 1500, static_cast<std::uint16_t>(static_cast<std::int16_t>(-600)),
                            "艾晟首次任务角度未立即发送");
    require(driver.apply_task_angles(16.0, -7.0, now + 10ms, fixture.error), "艾晟排队任务角度失败");
    auto tracking_frame = aisheng_telemetry(false, 3, 1);
    tracking_frame[4] |= 0x01;
    seal(tracking_frame, 3);
    transport.incoming.push_back(tracking_frame);
    driver.tick(now + 60ms);
    require(transport.outgoing.size() == begin + 1, "艾晟进入有效跟踪后仍发送了过期任务角度");

    now += 200ms;
    apply_auto_lock(now);
    now += 60ms;
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::EnableElectricLock}, now, fixture.error),
            "艾晟自动锁定后拒绝打开电锁");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "艾晟打开电锁前未先发 0xF5");
    now += 50ms;
    driver.tick(now);
    require_aisheng_command(transport, begin + 1, 0xE9, 0, 0, "艾晟打开电锁帧错误");
}

void test_repeat_send_failure() {
    {
        DriverFixture fixture("jielian_a2416a");
        auto& transport = *fixture.transport;
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now);
        const auto begin = transport.outgoing.size();
        const auto attempts_before = transport.send_attempts;
        transport.fail_on_send_attempt = attempts_before + 1;
        require(!fixture.driver->apply(PodCommand{PodCommandType::EnableDetection}, fixture.now + 1ms,
                                       fixture.error) &&
                    fixture.error == "模拟吊舱发送失败" &&
                    transport.outgoing.size() == begin &&
                    transport.send_attempts == attempts_before + 1 && !fixture.driver->has_pending_commands(),
                "捷联单帧离散指令发送失败时未立即停止并透传错误");
    }

    {
        DriverFixture fixture("jielian_a2416a");
        auto& transport = *fixture.transport;
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now);
        const auto begin = transport.outgoing.size();
        const auto attempts_before = transport.send_attempts;
        transport.fail_on_send_attempt = attempts_before + 1;
        require(!fixture.driver->apply(PodCommand{PodCommandType::AutoLockTarget}, fixture.now + 1ms,
                                       fixture.error) &&
                    transport.outgoing.size() == begin && transport.send_attempts == attempts_before + 1 &&
                    !fixture.driver->has_pending_commands(),
                "捷联自动锁定开启识别失败后未清空待发自动锁定帧");
        fixture.driver->tick(fixture.now + 300ms);
        require(transport.outgoing.size() == begin, "捷联自动锁定首帧失败后仍发送了后续帧");
    }

    {
        DriverFixture fixture("jielian_a2416a");
        auto& transport = *fixture.transport;
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now);
        require(fixture.driver->apply(PodCommand{PodCommandType::AutoLockTarget}, fixture.now + 1ms, fixture.error),
                "捷联未接受自动锁定");
        require(transport.outgoing.size() == 1 && transport.outgoing.back()[3] == 0x3F &&
                    fixture.driver->has_pending_commands(),
                "捷联自动锁定未立即发 0x3F 并排队 0x5F");
        transport.fail_on_send_attempt = transport.send_attempts + 1;
        fixture.driver->tick(fixture.now + 260ms);
        require(transport.outgoing.size() == 1 && !fixture.driver->has_pending_commands(),
                "捷联节拍发送 0x5F 失败后未清空队列");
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
        DriverFixture fixture("aisheng-d75");
        auto& transport = *fixture.transport;
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now);
        require(fixture.driver->apply(PodCommand{PodCommandType::AutoLockTarget}, fixture.now + 1ms, fixture.error),
                "艾晟未进入自动锁定测试状态");
        fixture.driver->tick(fixture.now + 60ms);
        const auto begin = transport.outgoing.size();
        const auto attempts_before = transport.send_attempts;
        transport.fail_on_send_attempt = attempts_before + 1;
        require(!fixture.driver->apply(point_command(0.5, 0.5), fixture.now + 120ms, fixture.error) &&
                    transport.outgoing.size() == begin && transport.send_attempts == attempts_before + 1,
                "艾晟退出自动锁定失败后仍发送了人工点选帧");
        fixture.driver->tick(fixture.now + 200ms);
        require(transport.outgoing.size() == begin, "艾晟退出自动锁定失败后队列未清空");
    }

    {
        DriverFixture fixture("aisheng-d75");
        auto& transport = *fixture.transport;
        transport.incoming.push_back(aisheng_telemetry(true));
        fixture.driver->tick(fixture.now);
        require(fixture.driver->apply(point_command(0.5, 0.5), fixture.now + 10ms, fixture.error),
                "艾晟未接受等待解锁的点选命令");
        transport.fail_on_send_attempt = transport.send_attempts + 1;
        transport.incoming.push_back(aisheng_telemetry(true));
        fixture.driver->tick(fixture.now + 360ms);
        const auto failed_size = transport.outgoing.size();
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now + 620ms);
        require(transport.outgoing.size() == failed_size,
                "艾晟自动解除电锁重试失败后仍执行了待发点选命令");
    }

    {
        DriverFixture fixture("aisheng-d75");
        auto& transport = *fixture.transport;
        transport.incoming.push_back(aisheng_telemetry(true));
        fixture.driver->tick(fixture.now);
        require(fixture.driver->apply(point_command(0.5, 0.5), fixture.now + 10ms, fixture.error),
                "艾晟未接受等待解锁的点选命令");
        transport.fail_on_send_attempt = transport.send_attempts + 1;
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now + 260ms);
        const auto failed_size = transport.outgoing.size();
        transport.incoming.push_back(aisheng_telemetry(false));
        fixture.driver->tick(fixture.now + 320ms);
        require(transport.outgoing.size() == failed_size, "艾晟待发点选发送失败后仍继续发送");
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
    require(driver.seeker_type() == plane::common::SeekerType::TwoAxisGimbal && driver.can_move() && !driver.tick(now),
            "中科未报告两轴导引头类型、转动能力或接受了错误帧头");
    require(transport.outgoing.size() == 1 && transport.outgoing.back().size() == 16 &&
                transport.outgoing.back()[2] == 0 && transport.outgoing.back().back() == 0x7B,
            "中科未发送空帧保活");

    transport.incoming.push_back(zhongke_telemetry());
    const auto telemetry = driver.tick(now + 1ms);
    require(telemetry && std::get<double>(telemetry->fields.at("俯仰角（°）")) == -10.0 &&
                std::get<double>(telemetry->fields.at("偏航角（°）")) == 17.3 &&
                telemetry->gimbal && telemetry->gimbal->pitch_deg == -10.0 &&
                telemetry->gimbal->yaw_deg == 17.3 && telemetry->gimbal->pitch_rate_deg_s == -1.06 &&
                telemetry->gimbal->yaw_rate_deg_s == 2.5 && !telemetry->gimbal->los_yaw_rate_deg_s &&
                !telemetry->gimbal->los_pitch_rate_deg_s &&
                std::get<double>(telemetry->fields.at("俯仰失调角（°）")) == -1.0 &&
                std::get<double>(telemetry->fields.at("偏航失调角（°）")) == 2.0 &&
                telemetry->pitch_misalignment_deg == -1.0 && telemetry->yaw_misalignment_deg == 2.0 &&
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
    auto& driver = *fixture.driver;
    auto& transport = *fixture.transport;
    auto now = fixture.now;
    auto frame = aisheng_telemetry(false);
    frame[4] = 0x49;  // bit0=跟踪有效, bit4..3=01 可见光, bit6..5=10 飞机/车辆, bit7=0
    frame[27] = 1;    // 0x3F 自主识别已启用
    frame[28] = 4;
    frame[40] = 4;
    frame[76] = 0;    // 实机 1.1.06 恒为 0
    seal(frame, 3);
    transport.incoming.push_back(frame);
    const auto telemetry = driver.tick(now);
    require(transport.outgoing.empty(), "捷联 TCP 驱动不应发送 0x00 心跳帧");
    require(telemetry && driver.seeker_type() == plane::common::SeekerType::Strapdown &&
                !driver.can_move() && telemetry->fields.count("俯仰角（°）") == 0 &&
                telemetry->fields.count("偏航角（°）") == 0 &&
                telemetry->fields.count("自动锁定已启用") == 0 &&
                telemetry->fields.count("导引头模式") == 0 &&
                telemetry->fields.count("变倍（×）") == 0 &&
                std::get<bool>(telemetry->fields.at("自主识别已启用")) &&
                std::get<std::string>(telemetry->fields.at("目标类型")) == "飞机/车辆" &&
                std::get<std::int64_t>(telemetry->fields.at("有效目标数")) == 2 &&
                !telemetry->auto_lock_enabled.has_value() &&
                telemetry->autonomous_detection_enabled == true && telemetry->tracking_valid,
            "捷联实机遥测解码错误");

    auto idle_frame = aisheng_telemetry(false);
    idle_frame[4] = 0x08;  // 未跟踪，固定目标
    idle_frame[27] = 0;
    idle_frame[76] = 0;
    seal(idle_frame, 3);
    transport.incoming.push_back(idle_frame);
    const auto idle_telemetry = driver.tick(now + 10ms);
    require(idle_telemetry && !idle_telemetry->tracking_valid &&
                idle_telemetry->autonomous_detection_enabled == false &&
                !std::get<bool>(idle_telemetry->fields.at("自主识别已启用")) &&
                std::get<std::string>(idle_telemetry->fields.at("目标类型")) == "固定目标",
            "捷联空闲态遥测解码错误");

    require(!driver.apply(PodCommand{PodCommandType::SetRate, 1, 1}, now + 10ms, fixture.error) &&
                transport.outgoing.empty(),
            "捷联机械指令被转发");

    // 每次测试前刷新遥测保活，按 250 ms 离散节拍推进时间
    auto refresh_and_tick = [&](Clock::time_point at) {
        transport.incoming.push_back(idle_frame);
        driver.tick(at);
    };

    now += 20ms;
    auto begin = transport.outgoing.size();
    require(driver.apply(point_command(0.5, 0.5), now, fixture.error), "捷联拒绝点选锁定");
    require_aisheng_command(transport, begin, 0xB7, 960, 540, "捷联点选锁定坐标或单帧发送错误");

    // 紧接着下发取消锁定：距上帧未满 250 ms，先排队；满 250 ms 发 0xF5，再满 250 ms 发 0x8E
    now += 20ms;
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::UnlockTarget}, now, fixture.error), "捷联拒绝取消锁定");
    require(transport.outgoing.size() == begin && driver.has_pending_commands(), "捷联 250 ms 冷却内未排队取消锁定");
    refresh_and_tick(now + 200ms);
    require(transport.outgoing.size() == begin, "捷联未满 250 ms 提前发送了 0xF5");
    refresh_and_tick(now + 230ms);
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "捷联取消锁定首帧未发送 0xF5");
    require(driver.has_pending_commands(), "捷联取消锁定首帧后 0x8E 未留在队列");
    // 队列中已有 0x8E 时重复调用 UnlockTarget 不应打断重来
    require(driver.apply(PodCommand{PodCommandType::UnlockTarget}, now + 350ms, fixture.error),
            "捷联重复调用取消锁定失败");
    refresh_and_tick(now + 470ms);
    require(transport.outgoing.size() == begin + 1, "捷联 0xF5 到 0x8E 未满 250 ms 提前发送");
    refresh_and_tick(now + 480ms);
    require_aisheng_command(transport, begin + 1, 0x8E, 0, 0, "捷联取消锁定第二帧未发送 0x8E");
    require(!driver.has_pending_commands(), "捷联取消锁定完成后队列未清空");

    now += 800ms;
    refresh_and_tick(now);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::EnableDetection}, now, fixture.error), "捷联拒绝开启目标检测");
    require_aisheng_command(transport, begin, 0x3F, 0, 0, "捷联开启目标检测单帧错误");

    now += 300ms;
    refresh_and_tick(now);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableDetection}, now, fixture.error), "捷联拒绝关闭目标检测");
    require_aisheng_command(transport, begin, 0xF3, 0, 0, "捷联关闭目标检测单帧错误");

    const auto apply_auto_lock = [&](Clock::time_point& at) {
        at += 300ms;
        refresh_and_tick(at);
        const auto offset = transport.outgoing.size();
        require(driver.apply(PodCommand{PodCommandType::AutoLockTarget}, at, fixture.error), "捷联拒绝自动锁定");
        require_aisheng_command(transport, offset, 0x3F, 0, 0, "捷联自动锁定未先发送单帧 0x3F");
        require(driver.has_pending_commands(), "捷联自动锁定 0x5F 未进入节拍队列");
        // 在 0x5F 尚未发送前重复调用 AutoLockTarget 不得清空队列饿死 0x5F
        at += 120ms;
        refresh_and_tick(at);
        require(driver.apply(PodCommand{PodCommandType::AutoLockTarget}, at, fixture.error),
                "捷联待发期间重复自动锁定失败");
        require(transport.outgoing.size() == offset + 1, "捷联未满 250 ms 提前发送了 0x5F");
        at += 130ms;
        refresh_and_tick(at);
        require_aisheng_command(transport, offset + 1, 0x5F, 0, 0, "捷联自动锁定间隔 250 ms 后未发送 0x5F");
        require(!driver.has_pending_commands(), "捷联自动锁定完成后队列未清空");
    };

    apply_auto_lock(now);
    now += 300ms;
    refresh_and_tick(now);
    begin = transport.outgoing.size();
    require(driver.apply(point_command(0.5, 0.5), now, fixture.error), "捷联自动锁定后拒绝人工点选");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "捷联人工点选前未先发单帧 0xF5");
    now += 250ms;
    refresh_and_tick(now);
    require_aisheng_command(transport, begin + 1, 0xB7, 960, 540, "捷联人工点选间隔 250 ms 后未发单帧 0xB7");

    apply_auto_lock(now);
    now += 300ms;
    refresh_and_tick(now);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableDetection}, now, fixture.error),
            "捷联自动锁定后拒绝关闭检测");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "捷联关闭检测前未先发单帧 0xF5");
    now += 250ms;
    refresh_and_tick(now);
    require_aisheng_command(transport, begin + 1, 0xF3, 0, 0, "捷联关闭检测间隔 250 ms 后未发单帧 0xF3");

    apply_auto_lock(now);
    now += 300ms;
    refresh_and_tick(now);
    begin = transport.outgoing.size();
    require(!driver.apply(PodCommand{PodCommandType::EnableElectricLock}, now, fixture.error) &&
                fixture.error == "捷联 A2416A 不支持电锁控制",
            "捷联错误接受电锁控制");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "捷联拒绝电锁前未退出自动锁定");

    apply_auto_lock(now);
    now += 300ms;
    refresh_and_tick(now);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::UnlockTarget}, now, fixture.error),
            "捷联自动锁定后拒绝取消锁定");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "捷联取消自动锁定首帧错误");
    now += 250ms;
    refresh_and_tick(now);
    require_aisheng_command(transport, begin + 1, 0x8E, 0, 0, "捷联取消自动锁定第二帧错误");

    now += 300ms;
    refresh_and_tick(now);
    const auto supported_size = transport.outgoing.size();
    require(!driver.apply(PodCommand{PodCommandType::EnableElectricLock}, now, fixture.error) &&
                fixture.error == "捷联 A2416A 不支持电锁控制" && transport.outgoing.size() == supported_size,
            "捷联接受电锁控制或发送了控制帧");

    // 遥测已确认自主识别开启（frame[27]==1）时，AutoLockTarget 跳过 0x3F 直接发送单帧 0x5F
    auto det_on_frame = idle_frame;
    det_on_frame[4] = 0x48;
    det_on_frame[27] = 1;
    seal(det_on_frame, 3);
    now += 300ms;
    transport.incoming.push_back(det_on_frame);
    driver.tick(now);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::AutoLockTarget}, now, fixture.error),
            "捷联自主识别已开启时拒绝自动锁定");
    require_aisheng_command(transport, begin, 0x5F, 0, 0, "捷联自主识别已开启时应直接发单帧 0x5F");
    require(!driver.has_pending_commands(), "捷联单帧 0x5F 发出后队列应为空");

    // 下发 DisableDetection（发出 0xF3）后，即使尚未收到 frame[27]==0 遥测，再次 AutoLockTarget 仍补发 0x3F -> 0x5F
    now += 300ms;
    transport.incoming.push_back(det_on_frame);
    driver.tick(now);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::DisableDetection}, now, fixture.error),
            "捷联自动锁定后关闭检测失败");
    require_aisheng_command(transport, begin, 0xF5, 0, 0, "捷联关闭检测前未发 0xF5");
    now += 250ms;
    transport.incoming.push_back(det_on_frame);
    driver.tick(now);
    require_aisheng_command(transport, begin + 1, 0xF3, 0, 0, "捷联关闭检测未发 0xF3");
    now += 250ms;
    // 刻意不再推送新遥测，测试发出 0xF3 后本地状态已清零
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::AutoLockTarget}, now, fixture.error),
            "捷联刚发 0xF3 后自动锁定失败");
    require_aisheng_command(transport, begin, 0x3F, 0, 0, "捷联发出 0xF3 后自动锁定必须先补发 0x3F");
    require(driver.has_pending_commands(), "捷联补发 0x3F 后 0x5F 应排队");
    now += 250ms;
    refresh_and_tick(now);
    require_aisheng_command(transport, begin + 1, 0x5F, 0, 0, "捷联补发 0x3F 后满 250 ms 未发 0x5F");

    // 遥测超时超过 1 s 后恢复，需先清理旧自主识别状态
    now += 1100ms;
    driver.tick(now);
    transport.incoming.push_back(idle_frame);
    driver.tick(now + 10ms);
    begin = transport.outgoing.size();
    require(driver.apply(PodCommand{PodCommandType::AutoLockTarget}, now + 10ms, fixture.error),
            "捷联遥测恢复后自动锁定失败");
    require_aisheng_command(transport, begin, 0x3F, 0, 0, "捷联遥测超时恢复且 frame[27]==0 时应先发 0x3F");
    now += 260ms;
    refresh_and_tick(now);
    require_aisheng_command(transport, begin + 1, 0x5F, 0, 0, "捷联遥测恢复后满 250 ms 未发 0x5F");

    const auto expired_size = transport.outgoing.size();
    require(!driver.apply(point_command(0.5, 0.5), now + 1001ms, fixture.error) &&
                fixture.error == "吊舱遥测未就绪" && transport.outgoing.size() == expired_size,
            "捷联在遥测过期后接受了点选锁定");
}

void test_jielian_stream_framing() {
    DriverFixture fixture("jielian_a2416a", /*with_forwarder=*/true);
    auto& transport = *fixture.transport;
    auto& forwarder = *fixture.forwarder;
    const auto now = fixture.now;

    auto frame1 = aisheng_telemetry(false);
    frame1[4] = 0x48;
    frame1[27] = 1;
    frame1[76] = 0;
    seal(frame1, 3);

    auto frame2 = aisheng_telemetry(false);
    frame2[4] = 0x49;
    frame2[27] = 1;
    frame2[76] = 0;
    seal(frame2, 3);

    auto bad_checksum = frame1;
    bad_checksum.back() ^= 0xFF;

    PodFrame stream{0x00, 0x55, 0xAA, 0x00};
    stream.insert(stream.end(), bad_checksum.begin(), bad_checksum.end());
    stream.insert(stream.end(), frame1.begin(), frame1.end());
    stream.insert(stream.end(), frame2.begin(), frame2.end());

    transport.incoming.emplace_back(stream.begin(), stream.begin() + 90);
    transport.incoming.emplace_back(stream.begin() + 90, stream.begin() + 215);
    transport.incoming.emplace_back(stream.begin() + 215, stream.end());

    const auto telemetry = fixture.driver->tick(now);
    require(telemetry && telemetry->tracking_valid &&
                std::get<bool>(telemetry->fields.at("自主识别已启用")) &&
                std::get<std::string>(telemetry->fields.at("目标类型")) == "飞机/车辆",
            "捷联流式拆帧或粘包重同步解码错误");
    require(forwarder.frames == std::vector<PodFrame>({frame1, frame2}),
            "捷联流式拆帧未按序仅转发有效 104 字节帧");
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
    require_valid_frames_are_forwarded("aisheng-d75", aisheng_telemetry(true), aisheng_telemetry(false));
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
                !make_pod_transport("ws://localhost:8001", local.text, error),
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

void test_aisheng_stream_framing() {
    DriverFixture fixture("aisheng-d75", true);
    fixture.transport->stream = true;
    auto first = aisheng_telemetry(true, 2, 1, 1);
    auto second = aisheng_telemetry(false, 3, 2, 2);
    auto bad = first;
    bad.back() ^= 0xFF;

    PodFrame stream = {0x00, 0x55, 0xAA, 0x00};
    stream.insert(stream.end(), bad.begin(), bad.end());
    stream.insert(stream.end(), first.begin(), first.end());
    stream.insert(stream.end(), second.begin(), second.end());

    std::optional<plane::camera::PodTelemetry> latest;
    for (std::size_t offset = 0; offset < stream.size(); offset += 17) {
        const auto end = std::min(stream.size(), offset + 17);
        fixture.transport->incoming.emplace_back(stream.begin() + static_cast<std::ptrdiff_t>(offset),
                                                 stream.begin() + static_cast<std::ptrdiff_t>(end));
        if (auto sample = fixture.driver->tick(fixture.now + std::chrono::milliseconds(offset))) {
            latest = std::move(sample);
        }
    }
    require(latest && std::get<std::string>(latest->fields.at("活动镜头")) == "长焦" &&
                latest->auto_lock_enabled == true,
            "艾晟流式拆包/粘包/坏帧重同步解码失败");
    require(fixture.forwarder->frames == std::vector<PodFrame>({first, second}),
            "艾晟流式拆帧后未逐帧原样转发有效 104 字节帧");

    // 模拟 TCP 重连（流重置）：半帧残留应被清空，不污染新连接帧
    fixture.transport->incoming.emplace_back(first.begin(), first.begin() + 40);
    fixture.driver->tick(fixture.now + 500ms);
    fixture.transport->stream_reset = true;
    fixture.transport->incoming.push_back(second);
    const auto after_reset = fixture.driver->tick(fixture.now + 520ms);
    require(after_reset && fixture.forwarder->frames.size() == 3 && fixture.forwarder->frames.back() == second,
            "艾晟 TCP 流重置后残留半帧污染了新连接遥测");
}

class LocalTcpServer {
   public:
    explicit LocalTcpServer(in_addr local_address) : fd(::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0)) {
        require(fd >= 0, "创建测试 TCP 监听 socket 失败");
        const int one = 1;
        ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        address.sin_family = AF_INET;
        address.sin_addr = local_address;
        require(::bind(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0,
                "绑定测试 TCP 监听 socket 失败");
        require(::listen(fd, 4) == 0, "监听测试 TCP socket 失败");
        socklen_t length = sizeof(address);
        require(::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &length) == 0, "读取测试 TCP 端口失败");
    }
    ~LocalTcpServer() { ::close(fd); }
    LocalTcpServer(const LocalTcpServer&) = delete;
    LocalTcpServer& operator=(const LocalTcpServer&) = delete;

    int accept_client(sockaddr_in& peer, int timeout_ms = 1000) const {
        pollfd readable{fd, POLLIN, 0};
        if (::poll(&readable, 1, timeout_ms) != 1) {
            return -1;
        }
        socklen_t peer_size = sizeof(peer);
        return ::accept(fd, reinterpret_cast<sockaddr*>(&peer), &peer_size);
    }

    int fd;
    sockaddr_in address{};
};

void test_tcp() {
    std::string error;
    require(!make_pod_transport("tcp://localhost:8001", "", error) && error == "pod_local_ip 未配置",
            "TCP 接受了缺失的 pod_local_ip");
    require(!make_pod_transport("tcp://localhost:8001", "invalid", error) &&
                error == "pod_local_ip 不是有效的单播 IPv4 地址: invalid",
            "TCP 接受了非法的 pod_local_ip");
    const auto local = local_ipv4();
    require(!make_pod_transport("tcp://localhost:65536", local.text, error) &&
                !make_pod_transport("tcp://:8001", local.text, error),
            "TCP 接受了非法的 pod_control_url");

    LocalTcpServer server(local.address);
    const std::string url = "tcp://" + local.text + ":" + std::to_string(ntohs(server.address.sin_port));
    auto transport = make_pod_transport(url, local.text, error);
    require(transport && transport->is_stream(), "创建 TCP 传输失败");

    auto forwarder_owned = std::make_unique<MemoryForwarder>();
    auto* forwarder = forwarder_owned.get();
    auto driver = make_pod_driver("aisheng-d75", std::move(transport), error, std::move(forwarder_owned),
                                  default_test_limits("aisheng-d75"));
    require(driver && driver->start(error), "启动艾晟 TCP 驱动失败");

    sockaddr_in peer{};
    int client_fd = server.accept_client(peer);
    require(client_fd >= 0 && peer.sin_addr.s_addr == local.address.s_addr,
            "TCP 客户端未连接或未使用配置的 pod_local_ip");

    auto frame1 = aisheng_telemetry(true, 2, 1, 1);
    auto frame2 = aisheng_telemetry(false, 3, 1, 2);
    PodFrame combined = frame1;
    combined.insert(combined.end(), frame2.begin(), frame2.end());
    require(::send(client_fd, combined.data(), 60, 0) == 60, "测试 TCP 发送分片 1 失败");
    require(::send(client_fd, combined.data() + 60, combined.size() - 60, 0) ==
                static_cast<ssize_t>(combined.size() - 60),
            "测试 TCP 发送分片 2 失败");

    std::optional<plane::camera::PodTelemetry> telemetry;
    const auto rx_deadline = Clock::now() + 1s;
    while (!telemetry && Clock::now() < rx_deadline) {
        telemetry = driver->tick(Clock::now());
        if (!telemetry) {
            std::this_thread::sleep_for(5ms);
        }
    }
    require(telemetry && telemetry->auto_lock_enabled == true &&
                std::get<std::string>(telemetry->fields.at("活动镜头")) == "长焦" &&
                forwarder->frames == std::vector<PodFrame>({frame1, frame2}),
            "TCP 实链路流式接收或原始帧转发失败");

    // 建连首批遥测最新帧处于长焦，驱动应立即自动发送单帧 0x53 切至短焦（广角）
    {
        pollfd auto_wide_readable{client_fd, POLLIN, 0};
        require(::poll(&auto_wide_readable, 1, 500) == 1, "TCP 建连长焦后未自动发送 0x53");
        std::array<std::uint8_t, 64> rx_auto_wide{};
        const ssize_t auto_wide_len = ::recv(client_fd, rx_auto_wide.data(), rx_auto_wide.size(), 0);
        require(auto_wide_len == 45 && rx_auto_wide[0] == 0xAA && rx_auto_wide[1] == 0x55 &&
                    rx_auto_wide[2] == 0x2D && rx_auto_wide[3] == 0x53,
                "TCP 建连长焦后自动下发的 45 字节 0x53 控制帧错误");
    }

    // 等待 >=50ms 离散帧间隔后测试显式下发 0x3F
    std::this_thread::sleep_for(60ms);
    require(driver->apply(PodCommand{PodCommandType::EnableDetection}, Clock::now(), error),
            "TCP 实链路发送 0x3F 失败");
    pollfd readable{client_fd, POLLIN, 0};
    require(::poll(&readable, 1, 500) == 1, "测试 TCP 服务端未收到控制帧");
    std::array<std::uint8_t, 64> rx_cmd{};
    const ssize_t cmd_len = ::recv(client_fd, rx_cmd.data(), rx_cmd.size(), 0);
    require(cmd_len == 45 && rx_cmd[0] == 0xAA && rx_cmd[1] == 0x55 && rx_cmd[2] == 0x2D && rx_cmd[3] == 0x3F,
            "测试 TCP 服务端收到的 45 字节控制帧错误");

    // 模拟服务端断开后重新接受连接，验证客户端自动重连并恢复遥测
    ::close(client_fd);
    int reconnected_fd = -1;
    const auto reconnect_deadline = Clock::now() + 1500ms;
    while (reconnected_fd < 0 && Clock::now() < reconnect_deadline) {
        driver->tick(Clock::now());
        reconnected_fd = server.accept_client(peer, 30);
    }
    require(reconnected_fd >= 0, "TCP 对端断开后客户端未自动重连");
    require(::send(reconnected_fd, frame1.data(), frame1.size(), 0) == static_cast<ssize_t>(frame1.size()),
            "TCP 重连后发送遥测失败");
    std::optional<plane::camera::PodTelemetry> recovered;
    const auto recover_deadline = Clock::now() + 1s;
    while (!recovered && Clock::now() < recover_deadline) {
        recovered = driver->tick(Clock::now());
        if (!recovered) {
            std::this_thread::sleep_for(5ms);
        }
    }
    require(recovered && std::get<std::string>(recovered->fields.at("活动镜头")) == "广角",
            "TCP 重连后未恢复遥测解码");
    ::close(reconnected_fd);
    driver->stop();

    // 验证捷联 A2416A 真实回环 TCP 流式收发（无 0x00 心跳，单帧离散控制）
    {
        LocalTcpServer jielian_server(local.address);
        const std::string jielian_url =
            "tcp://" + local.text + ":" + std::to_string(ntohs(jielian_server.address.sin_port));
        auto jielian_transport = make_pod_transport(jielian_url, local.text, error);
        require(jielian_transport && jielian_transport->is_stream(), "创建捷联 TCP 传输失败");
        auto jielian_forwarder_owned = std::make_unique<MemoryForwarder>();
        auto* jielian_forwarder = jielian_forwarder_owned.get();
        auto jielian_driver = make_pod_driver("jielian_a2416a", std::move(jielian_transport), error,
                                              std::move(jielian_forwarder_owned));
        require(jielian_driver && jielian_driver->start(error), "启动捷联 TCP 驱动失败");

        sockaddr_in jielian_peer{};
        int jielian_fd = jielian_server.accept_client(jielian_peer);
        require(jielian_fd >= 0 && jielian_peer.sin_addr.s_addr == local.address.s_addr,
                "捷联 TCP 客户端未连接或未使用配置的 pod_local_ip");

        auto jl1 = aisheng_telemetry(false);
        jl1[4] = 0x48;
        jl1[27] = 1;
        jl1[76] = 0;
        seal(jl1, 3);
        auto jl2 = aisheng_telemetry(false);
        jl2[4] = 0x49;
        jl2[27] = 1;
        jl2[76] = 0;
        seal(jl2, 3);
        PodFrame jl_combined = jl1;
        jl_combined.insert(jl_combined.end(), jl2.begin(), jl2.end());
        require(::send(jielian_fd, jl_combined.data(), 50, 0) == 50, "捷联 TCP 发送分片 1 失败");
        require(::send(jielian_fd, jl_combined.data() + 50, jl_combined.size() - 50, 0) ==
                    static_cast<ssize_t>(jl_combined.size() - 50),
                "捷联 TCP 发送分片 2 失败");

        std::optional<plane::camera::PodTelemetry> jl_telemetry;
        const auto jl_deadline = Clock::now() + 1s;
        while (!jl_telemetry && Clock::now() < jl_deadline) {
            jl_telemetry = jielian_driver->tick(Clock::now());
            if (!jl_telemetry) {
                std::this_thread::sleep_for(5ms);
            }
        }
        require(jl_telemetry && jl_telemetry->tracking_valid && !jl_telemetry->auto_lock_enabled.has_value() &&
                    std::get<bool>(jl_telemetry->fields.at("自主识别已启用")) &&
                    jielian_forwarder->frames == std::vector<PodFrame>({jl1, jl2}),
                "捷联 TCP 实链路流式接收或原始帧转发失败");

        require(jielian_driver->apply(PodCommand{PodCommandType::EnableDetection}, Clock::now(), error),
                "捷联 TCP 实链路发送 0x3F 失败");
        pollfd jl_readable{jielian_fd, POLLIN, 0};
        require(::poll(&jl_readable, 1, 500) == 1, "捷联 TCP 服务端未收到控制帧");
        std::array<std::uint8_t, 64> jl_rx{};
        const ssize_t jl_len = ::recv(jielian_fd, jl_rx.data(), jl_rx.size(), 0);
        require(jl_len == 45 && jl_rx[0] == 0xAA && jl_rx[1] == 0x55 && jl_rx[2] == 0x2D && jl_rx[3] == 0x3F,
                "捷联 TCP 服务端收到的单帧 45 字节控制帧错误");
        ::close(jielian_fd);
        jielian_driver->stop();
    }

    auto unavailable = make_pod_transport(url, "192.0.2.1", error);
    require(unavailable && !unavailable->start(error) &&
                error.find("绑定吊舱 TCP 本地地址失败") == 0,
            "TCP 未报告 pod_local_ip 尚未配置在本机");
}

void write_all_fd(int fd, const std::uint8_t* data, std::size_t size, const char* detail) {
    std::size_t offset = 0;
    while (offset < size) {
        const ssize_t written = ::write(fd, data + offset, size - offset);
        require(written > 0, detail);
        offset += static_cast<std::size_t>(written);
    }
}

PodFrame read_from_fd(int fd, std::size_t expected_min_bytes, int timeout_ms) {
    PodFrame collected;
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (collected.size() < expected_min_bytes && Clock::now() < deadline) {
        const auto remaining =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
        pollfd readable{fd, POLLIN, 0};
        if (::poll(&readable, 1, static_cast<int>(std::max<long long>(remaining, 1))) != 1) {
            break;
        }
        std::array<std::uint8_t, 256> buffer{};
        const ssize_t n = ::read(fd, buffer.data(), buffer.size());
        if (n <= 0) {
            break;
        }
        collected.insert(collected.end(), buffer.begin(), buffer.begin() + n);
    }
    return collected;
}

void test_serial() {
    std::string error;
    require(!make_pod_transport("serial:///dev/ttyS0:12345", "", error) &&
                !make_pod_transport("serial://dev/ttyS0:115200", "", error) &&
                !make_pod_transport("serial:///dev/ttyS0:", "", error) &&
                !make_pod_transport("serial://:115200", "", error),
            "串口传输接受了非法设备路径或波特率");

    // 艾晟 230400 8N1 串口双向收发与流式拆帧（不依赖 pod_local_ip）
    {
        const int master = ::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
        require(master >= 0 && ::grantpt(master) == 0 && ::unlockpt(master) == 0, "创建艾晟测试伪终端失败");
        const char* device = ::ptsname(master);
        require(device != nullptr, "读取艾晟测试伪终端路径失败");

        auto transport = make_pod_transport("serial://" + std::string(device) + ":230400", "", error);
        require(transport && transport->is_stream(), "串口传输未支持空 pod_local_ip 或未声明流式模式");
        auto forwarder_owned = std::make_unique<MemoryForwarder>();
        auto* forwarder = forwarder_owned.get();
        auto driver = make_pod_driver("aisheng-d75", std::move(transport), error, std::move(forwarder_owned),
                                  default_test_limits("aisheng-d75"));
        require(driver && driver->start(error), "启动艾晟串口驱动失败");

        const int slave = ::open(device, O_RDWR | O_NOCTTY | O_CLOEXEC);
        termios options{};
        require(slave >= 0 && ::tcgetattr(slave, &options) == 0, "读取吊舱串口实际参数失败");
        bool no_flow_control = (options.c_iflag & (IXON | IXOFF | IXANY)) == 0;
#ifdef CRTSCTS
        no_flow_control = no_flow_control && (options.c_cflag & CRTSCTS) == 0;
#endif
        require((options.c_cflag & CSIZE) == CS8 && (options.c_cflag & (PARENB | CSTOPB)) == 0 &&
                    no_flow_control && (options.c_lflag & (ICANON | ECHO)) == 0 &&
                    (options.c_oflag & OPOST) == 0 && ::cfgetospeed(&options) == B230400,
                "吊舱串口未配置为 raw 8N1 230400 无流控");
        ::close(slave);

        auto frame1 = aisheng_telemetry(true, 2, 1, 1);
        auto frame2 = aisheng_telemetry(false, 3, 2, 2);
        auto bad = frame1;
        bad.back() ^= 0xFF;
        PodFrame payload{0x00, 0x55, 0xAA};
        payload.insert(payload.end(), bad.begin(), bad.end());
        payload.insert(payload.end(), frame1.begin(), frame1.end());
        payload.insert(payload.end(), frame2.begin(), frame2.end());
        write_all_fd(master, payload.data(), 75, "写入艾晟串口测试分片 1 失败");
        write_all_fd(master, payload.data() + 75, payload.size() - 75, "写入艾晟串口测试分片 2 失败");

        std::optional<plane::camera::PodTelemetry> telemetry;
        const auto rx_deadline = Clock::now() + 1s;
        while (forwarder->frames.size() < 2 && Clock::now() < rx_deadline) {
            if (auto sample = driver->tick(Clock::now())) {
                telemetry = std::move(sample);
            }
            if (forwarder->frames.size() < 2) {
                std::this_thread::sleep_for(5ms);
            }
        }
        require(telemetry && telemetry->auto_lock_enabled == true &&
                    forwarder->frames == std::vector<PodFrame>({frame1, frame2}),
                "艾晟串口流式拆帧或转发失败");

        // 建连首批遥测最新帧处于长焦，串口链路同样自动发送单帧 0x53 切至短焦（广角）
        const auto tx_auto_wide = read_from_fd(master, 45, 500);
        require(tx_auto_wide.size() == 45 && tx_auto_wide[0] == 0xAA && tx_auto_wide[1] == 0x55 &&
                    tx_auto_wide[2] == 0x2D && tx_auto_wide[3] == 0x53,
                "艾晟串口建连长焦后自动发送的 45 字节 0x53 控制帧错误");

        std::this_thread::sleep_for(60ms);
        require(driver->apply(PodCommand{PodCommandType::EnableDetection}, Clock::now(), error),
                "艾晟串口发送 0x3F 失败");
        const auto tx_cmd = read_from_fd(master, 45, 500);
        require(tx_cmd.size() == 45 && tx_cmd[0] == 0xAA && tx_cmd[1] == 0x55 && tx_cmd[2] == 0x2D &&
                    tx_cmd[3] == 0x3F,
                "艾晟串口发送的 45 字节控制帧错误");

        driver->stop();
        ::close(master);
    }

    // 中科 115200 8N1 串口两字节帧头流式拆帧与命令发送
    {
        const int master = ::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
        require(master >= 0 && ::grantpt(master) == 0 && ::unlockpt(master) == 0, "创建中科测试伪终端失败");
        const char* device = ::ptsname(master);
        require(device != nullptr, "读取中科测试伪终端路径失败");

        auto transport = make_pod_transport("serial://" + std::string(device) + ":115200", "", error);
        require(transport && transport->is_stream(), "创建中科串口传输失败");
        auto forwarder_owned = std::make_unique<MemoryForwarder>();
        auto* forwarder = forwarder_owned.get();
        auto driver = make_pod_driver("zhongke_d80", std::move(transport), error, std::move(forwarder_owned),
                                      default_test_limits("zhongke_d80"));
        require(driver && driver->start(error), "启动中科串口驱动失败");

        auto zk1 = zhongke_telemetry();
        auto zk2 = zk1;
        zk2[4] = 30;
        seal(zk2, 0);
        auto zk_bad = zk1;
        zk_bad.back() ^= 0xFF;
        PodFrame payload{0xFF, 0xEE, 0x00};
        payload.insert(payload.end(), zk_bad.begin(), zk_bad.end());
        payload.insert(payload.end(), zk1.begin(), zk1.end());
        payload.insert(payload.end(), zk2.begin(), zk2.end());
        write_all_fd(master, payload.data(), 25, "写入中科串口测试分片 1 失败");
        write_all_fd(master, payload.data() + 25, payload.size() - 25, "写入中科串口测试分片 2 失败");

        std::optional<plane::camera::PodTelemetry> telemetry;
        const auto rx_deadline = Clock::now() + 1s;
        while (forwarder->frames.size() < 2 && Clock::now() < rx_deadline) {
            if (auto sample = driver->tick(Clock::now())) {
                telemetry = std::move(sample);
            }
            if (forwarder->frames.size() < 2) {
                std::this_thread::sleep_for(5ms);
            }
        }
        require(telemetry && telemetry->tracking_valid &&
                    forwarder->frames == std::vector<PodFrame>({zk1, zk2}),
                "中科串口流式拆帧或转发失败");

        // 排空 tick 触发的保活帧后发送 0x07 检测开启指令
        (void)read_from_fd(master, 16, 100);
        require(driver->apply(PodCommand{PodCommandType::EnableDetection}, Clock::now(), error),
                "中科串口发送 0x07 失败");
        const auto tx_cmd = read_from_fd(master, 16, 500);
        require(tx_cmd.size() >= 16 && tx_cmd[tx_cmd.size() - 16] == 0xEB &&
                    tx_cmd[tx_cmd.size() - 15] == 0x90 && tx_cmd[tx_cmd.size() - 14] == 0x07,
                "中科串口发送的 16 字节控制帧错误");

        driver->stop();
        ::close(master);
    }
}

void test_rx_notify_immediate_wakeup() {
    const int master = ::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
    require(master >= 0 && ::grantpt(master) == 0 && ::unlockpt(master) == 0, "创建异步通知测试伪终端失败");
    const char* device = ::ptsname(master);
    require(device != nullptr, "读取异步通知测试伪终端路径失败");

    std::string error;
    auto transport = make_pod_transport("serial://" + std::string(device) + ":230400", "", error);
    require(transport != nullptr, "创建异步通知测试串口传输失败");
    auto driver =
        make_pod_driver("aisheng-d75", std::move(transport), error, nullptr, default_test_limits("aisheng-d75"));
    require(driver != nullptr, "创建异步通知测试驱动失败");

    std::mutex notify_mutex;
    std::condition_variable notify_cv;
    bool notified = false;
    driver->set_rx_notify([&]() {
        {
            std::lock_guard<std::mutex> lock(notify_mutex);
            notified = true;
        }
        notify_cv.notify_one();
    });
    require(driver->start(error), "启动异步通知测试驱动失败");

    // 验证吊舱字节到达时独立 I/O 线程在远低于 200 ms 的延迟内触发 set_rx_notify 回调并立即解码最新帧
    auto frame = aisheng_telemetry(true);
    const auto start_at = Clock::now();
    write_all_fd(master, frame.data(), frame.size(), "异步通知测试写入遥测帧失败");
    {
        std::unique_lock<std::mutex> lock(notify_mutex);
        require(notify_cv.wait_for(lock, 200ms, [&]() { return notified; }),
                "吊舱遥测到达未触发 set_rx_notify 回调");
    }
    const auto elapsed = Clock::now() - start_at;
    require(elapsed < 100ms, "吊舱 set_rx_notify 唤醒延迟过高");

    std::optional<plane::camera::PodTelemetry> telemetry;
    const auto deadline = Clock::now() + 200ms;
    while (!telemetry && Clock::now() < deadline) {
        telemetry = driver->tick(Clock::now());
        if (!telemetry) {
            std::this_thread::sleep_for(2ms);
        }
    }
    require(telemetry && telemetry->gimbal && telemetry->gimbal->yaw_deg == 7.0 &&
                telemetry->gimbal->pitch_deg == -12.0,
            "异步通知唤醒后未能立即解码最新吊舱遥测");

    driver->stop();
    driver->set_rx_notify({});
    ::close(master);
}

void test_lazy_fields_decoding() {
    auto verify_model = [](std::string_view model, const PodFrame& sample_frame) {
        std::string error;
        auto fast_transport_owned = std::make_unique<MemoryTransport>();
        auto* fast_transport = fast_transport_owned.get();
        auto fast_driver =
            make_pod_driver(model, std::move(fast_transport_owned), error, nullptr, default_test_limits(model));
        require(fast_driver && fast_driver->start(error), "启动快速解码测试驱动失败");

        auto full_transport_owned = std::make_unique<MemoryTransport>();
        auto* full_transport = full_transport_owned.get();
        auto full_driver =
            make_pod_driver(model, std::move(full_transport_owned), error, nullptr, default_test_limits(model));
        require(full_driver && full_driver->start(error), "启动完整解码测试驱动失败");

        const auto now = Clock::now();
        fast_transport->incoming.push_back(sample_frame);
        full_transport->incoming.push_back(sample_frame);

        const auto fast_sample = fast_driver->tick(now, /*include_fields=*/false);
        const auto full_sample = full_driver->tick(now, /*include_fields=*/true);
        require(fast_sample.has_value() && full_sample.has_value(), "延迟字段解码测试未返回有效遥测");
        require(fast_sample->fields.empty(), "include_fields=false 时不应预先构造 fields 字典");
        require(fast_sample->fields_decoder != nullptr && fast_sample->raw_frame == sample_frame,
                "include_fields=false 时应携带原始帧和字段解码器");
        require(fast_sample->tracking_valid == full_sample->tracking_valid &&
                    fast_sample->auto_lock_enabled == full_sample->auto_lock_enabled &&
                    fast_sample->gimbal.has_value() == full_sample->gimbal.has_value(),
                "快速解码标量状态与完整解码不一致");

        std::map<std::string, plane::common::PodStateField> lazy_fields;
        fast_sample->fields_decoder(fast_sample->raw_frame, lazy_fields);
        require(!full_sample->fields.empty() && lazy_fields == full_sample->fields,
                "按需调用 fields_decoder 生成的字典与完整解码结果不一致");
    };

    verify_model("aisheng-d75", aisheng_telemetry(true));
    verify_model("aisheng-d65", aisheng_telemetry(true));
    verify_model("jielian_a2416a", aisheng_telemetry(true));
    verify_model("zhongke_d80", zhongke_telemetry());
}

void test_motion_limits_from_ini() {
    std::string error;
    // 两轴型号缺失或非法机械限位时必须拒绝构造，捷联型号允许空限位。
    for (const char* model : {"aisheng-d75", "aisheng-d65", "zhongke_d80"}) {
        require(!make_pod_driver(model, std::make_unique<MemoryTransport>(), error),
                "两轴吊舱驱动接受了缺失的机械限位配置");
        require(!error.empty(), "两轴吊舱缺少限位失败时未返回错误信息");
        const PodMotionLimits invalid_limits{10.0, 10.0, -50.0, 20.0, 30.0, 30.0};
        require(!make_pod_driver(model, std::make_unique<MemoryTransport>(), error, nullptr, invalid_limits),
                "两轴吊舱驱动接受了非法的机械限位配置");
    }
    require(make_pod_driver("jielian_a2416a", std::make_unique<MemoryTransport>(), error) != nullptr,
            "捷联驱动不应要求机械限位配置");

    char tmpl[] = "/tmp/plane-pod-limits-XXXXXX";
    const int fd = mkstemp(tmpl);
    require(fd >= 0, "创建导引头限位测试临时文件失败");
    ::close(fd);
    struct TempFileGuard {
        std::string path;
        ~TempFileGuard() {
            std::error_code ec;
            std::filesystem::remove(path, ec);
        }
    } guard{tmpl};

    const auto write_ini = [&](const std::string& content) {
        std::ofstream out(guard.path, std::ios::binary | std::ios::trunc);
        out << content;
        require(static_cast<bool>(out), "写入导引头限位测试 INI 失败");
    };

    // 支持 UTF-8 BOM、行内注释与非 [seeker] 节忽略，并解析不对称方位角与分轴角速度上限。
    write_ini("\xEF\xBB\xBF[optics]\nhfov_deg = 37.0\n\n[seeker]\n"
              "mount_yaw_deg = 0.0\nmount_pitch_deg = 90.0\n"
              "az_min_deg = -45.0 # 方位下限\naz_max_deg = 70.0\n"
              "el_min_deg = -50.0\nel_max_deg = 25.0\n"
              "az_rate_max_deg_s = 30.0 ; 方位最大角速度\nel_rate_max_deg_s = 15.0\n"
              "state_timeout_s = 0.1\n");
    PodMotionLimits loaded;
    require(load_pod_motion_limits_from_ini(guard.path, loaded, error) && error.empty(),
            "解析合法导引头 INI 机械限位失败");
    require(loaded.min_yaw_deg == -45.0 && loaded.max_yaw_deg == 70.0 && loaded.min_pitch_deg == -50.0 &&
                loaded.max_pitch_deg == 25.0 && loaded.max_yaw_rate_deg_s == 30.0 &&
                loaded.max_pitch_rate_deg_s == 15.0,
            "解析出的导引头机械限位数值与 INI 不符");

    const auto decode_i16 = [](const PodFrame& frame, std::size_t offset) {
        const int value = static_cast<int>(frame[offset] | (frame[offset + 1] << 8));
        return value >= 0x8000 ? value - 0x10000 : value;
    };

    // 验证不对称角度限位与分轴角速度限幅在驱动中实际生效（艾晟与中科）。
    {
        DriverFixture fixture("aisheng-d75", false, loaded);
        fixture.transport->incoming.push_back(aisheng_telemetry(false));
        require(fixture.driver->tick(fixture.now).has_value(), "艾晟自定义限位测试未收到初始遥测");
        require(!fixture.driver->apply(PodCommand{PodCommandType::SetAngles, 0, 0, 0, -46.0}, fixture.now + 60ms,
                                       fixture.error) &&
                    fixture.error == "指定吊舱角度超出机械限位",
                "艾晟未拦截低于自定义 az_min_deg 的方位角");
        require(fixture.driver->apply(PodCommand{PodCommandType::SetAngles, 0, 0, 25.0, 70.0}, fixture.now + 120ms,
                                      fixture.error),
                "艾晟拒绝了自定义限位边界内的合法角度");
        require(!fixture.driver->apply(PodCommand{PodCommandType::SetAngles, 0, 0, 26.0, 0.0}, fixture.now + 180ms,
                                       fixture.error),
                "艾晟未拦截超出自定义 el_max_deg 的俯仰角");
        fixture.transport->outgoing.clear();
        require(fixture.driver->apply(PodCommand{PodCommandType::SetRate, 40.0, -50.0}, fixture.now + 240ms,
                                      fixture.error) &&
                    fixture.transport->outgoing.size() == 1,
                "艾晟自定义角速度限幅下发失败");
        const auto& frame = fixture.transport->outgoing.back();
        const int raw_yaw = decode_i16(frame, 4);
        const int raw_pitch = decode_i16(frame, 6);
        require(raw_yaw == -100 && raw_pitch == 100, "艾晟超出 0xB1 满量程时未饱和在 [-100, +100]");

        PodMotionLimits fine_rate_limits = loaded;
        fine_rate_limits.max_yaw_rate_deg_s = 8.0;
        fine_rate_limits.max_pitch_rate_deg_s = 4.5;
        DriverFixture fine_fixture("aisheng-d75", false, fine_rate_limits);
        fine_fixture.transport->incoming.push_back(aisheng_telemetry(false));
        require(fine_fixture.driver->tick(fine_fixture.now).has_value(), "艾晟细粒度限速测试未收到初始遥测");
        require(fine_fixture.driver->apply(PodCommand{PodCommandType::SetRate, 20.0, -20.0},
                                           fine_fixture.now + 60ms, fine_fixture.error) &&
                    fine_fixture.transport->outgoing.size() == 1,
                "艾晟细粒度自定义角速度限幅下发失败");
        const auto& fine_frame = fine_fixture.transport->outgoing.back();
        require(decode_i16(fine_frame, 4) == -80 && decode_i16(fine_frame, 6) == 45,
                "艾晟未按自定义 az_rate_max_deg_s / el_rate_max_deg_s 分轴限幅");
    }
    // 验证艾晟 D65 大范围机械限位（方位 ±110°、俯仰 -85°～+25°）及协议收发、自动锁定与状态转发。
    {
        write_ini("[seeker]\nmount_yaw_deg = 0.0\nmount_pitch_deg = 90.0\n"
                  "az_min_deg = -110.0\naz_max_deg = 110.0\n"
                  "el_min_deg = -85.0\nel_max_deg = 25.0\n"
                  "az_rate_max_deg_s = 60.0\nel_rate_max_deg_s = 60.0\n"
                  "state_timeout_s = 0.1\n");
        PodMotionLimits d65_limits;
        require(load_pod_motion_limits_from_ini(guard.path, d65_limits, error) && error.empty(),
                "解析艾晟 D65 机械限位 INI 失败");
        DriverFixture d65("aisheng-d65", true, d65_limits);
        require(d65.driver->seeker_type() == plane::common::SeekerType::TwoAxisGimbal && d65.driver->can_move(),
                "艾晟 D65 seeker_type 必须为 TwoAxisGimbal");
        const auto sample = aisheng_telemetry(/*locked=*/false, /*mode=*/3, /*target_count=*/1, /*lens=*/1);
        d65.transport->incoming.push_back(sample);
        const auto telemetry = d65.driver->tick(d65.now);
        require(telemetry.has_value() && telemetry->auto_lock_enabled == true && d65.forwarder->frames.size() == 1 &&
                    d65.forwarder->frames.front() == sample,
                "艾晟 D65 遥测解码与原始帧转发异常");
        // 遥测已报告硬件处于自动锁定（mode=3），双向同步后人工 SetAngles 应先补发 0xF5 退出自动锁定，再发 0x90。
        require(d65.driver->apply(PodCommand{PodCommandType::SetAngles, 0, 0, -40.0, 95.0}, d65.now + 60ms,
                                  d65.error) &&
                    d65.transport->outgoing.size() == 1 && d65.transport->outgoing.back()[3] == 0xF5,
                "艾晟 D65 遥测同步自动锁定态后，人工 SetAngles 未先发送 0xF5 退出自动锁定");
        d65.transport->incoming.push_back(aisheng_telemetry(/*locked=*/false, /*mode=*/0, /*target_count=*/0,
                                                            /*lens=*/1));
        require(d65.driver->tick(d65.now + 120ms).has_value() && d65.transport->outgoing.size() == 2 &&
                    d65.transport->outgoing.back()[3] == 0x90,
                "艾晟 D65 拒绝了超出 D75 但在 D65 限位内的合法大角度 (yaw=95, pitch=-40)");
        require(decode_i16(d65.transport->outgoing.back(), 4) == 9500 &&
                    decode_i16(d65.transport->outgoing.back(), 6) == -4000,
                "艾晟 D65 0x90 大角度编码不正确");
        require(d65.driver->apply(PodCommand{PodCommandType::SetAngles, 0, 0, -85.0, -110.0}, d65.now + 180ms,
                                  d65.error) &&
                    d65.driver->apply(PodCommand{PodCommandType::SetAngles, 0, 0, 25.0, 110.0}, d65.now + 240ms,
                                      d65.error),
                "艾晟 D65 边界角度 [-110, 110] / [-85, 25] 下发失败");
        require(!d65.driver->apply(PodCommand{PodCommandType::SetAngles, 0, 0, 0.0, 111.0}, d65.now + 300ms,
                                   d65.error) &&
                    !d65.driver->apply(PodCommand{PodCommandType::SetAngles, 0, 0, -86.0, 0.0}, d65.now + 360ms,
                                       d65.error) &&
                    !d65.driver->apply(PodCommand{PodCommandType::SetAngles, 0, 0, 26.0, 0.0}, d65.now + 420ms,
                                       d65.error),
                "艾晟 D65 未拦截超出 [-110, 110] / [-85, 25] 机械限位的角度");
    }
    {
        DriverFixture fixture("zhongke_d80", false, loaded);
        fixture.transport->incoming.push_back(zhongke_telemetry());
        require(fixture.driver->tick(fixture.now).has_value(), "中科自定义限位测试未收到初始遥测");
        require(!fixture.driver->apply(PodCommand{PodCommandType::SetAngles, 0, 0, 0, -46.0}, fixture.now + 10ms,
                                       fixture.error),
                "中科未拦截低于自定义 az_min_deg 的方位角");
        require(fixture.driver->apply(PodCommand{PodCommandType::SetAngles, 0, 0, 25.0, 70.0}, fixture.now + 20ms,
                                      fixture.error),
                "中科拒绝了自定义限位边界内的合法角度");
        fixture.transport->outgoing.clear();
        require(fixture.driver->apply(PodCommand{PodCommandType::SetRate, -30.0, 50.0}, fixture.now + 30ms,
                                      fixture.error) &&
                    fixture.transport->outgoing.size() == 1,
                "中科自定义角速度限幅下发失败");
        const auto& frame = fixture.transport->outgoing.back();
        const int raw_yaw = decode_i16(frame, 3);
        const int raw_pitch = decode_i16(frame, 5);
        require(raw_yaw == 300 && raw_pitch == -150,
                "中科未按自定义 az_rate_max_deg_s / el_rate_max_deg_s 分轴限幅");
    }

    // 校验缺失文件、缺节、缺键、重复键与非法值失败且不破坏已有输出。
    const PodMotionLimits saved = loaded;
    require(!load_pod_motion_limits_from_ini(guard.path + ".missing", loaded, error) &&
                loaded.min_yaw_deg == saved.min_yaw_deg,
            "缺失文件时 load_pod_motion_limits_from_ini 应失败");
    write_ini("[optics]\nhfov_deg = 37.0\n");
    require(!load_pod_motion_limits_from_ini(guard.path, loaded, error), "缺少 [seeker] 节时应失败");
    write_ini("[seeker]\naz_min_deg = -60\naz_max_deg = 60\nel_min_deg = -80\nel_max_deg = 30\naz_rate_max_deg_s = 60\n");
    require(!load_pod_motion_limits_from_ini(guard.path, loaded, error), "缺少 el_rate_max_deg_s 时应失败");
    write_ini("[seeker]\naz_min_deg = -60\naz_min_deg = -50\naz_max_deg = 60\n"
              "el_min_deg = -80\nel_max_deg = 30\naz_rate_max_deg_s = 60\nel_rate_max_deg_s = 60\n");
    require(!load_pod_motion_limits_from_ini(guard.path, loaded, error), "重复键时应失败");
    write_ini("[seeker]\naz_min_deg = -60\naz_max_deg = 60\n"
              "el_min_deg = -80\nel_max_deg = 100\naz_rate_max_deg_s = 60\nel_rate_max_deg_s = 60\n");
    require(!load_pod_motion_limits_from_ini(guard.path, loaded, error) && loaded.max_pitch_deg == saved.max_pitch_deg,
            "俯仰越界时应失败且保留原值");
    write_ini("[seeker]\naz_min_deg = -60\naz_max_deg = 60\n"
              "el_min_deg = -80\nel_max_deg = 30\naz_rate_max_deg_s = 4000\nel_rate_max_deg_s = 60\n");
    require(!load_pod_motion_limits_from_ini(guard.path, loaded, error), "超过 3600 °/s 的最大角速度应被拒绝");
}

void test_driver_hardening_and_transport_concurrency() {
    // 1. 艾晟 set_detection(true) 去重，且遥测超时后自动复位 auto_lock_active_。
    {
        DriverFixture fixture("aisheng-d75");
        fixture.transport->incoming.push_back(aisheng_telemetry(/*tracking=*/false, /*servo=*/4, /*mode=*/0));
        require(fixture.driver->tick(fixture.now).has_value(), "初始遥测未就绪");
        require(fixture.driver->apply(PodCommand{PodCommandType::AutoLockTarget}, fixture.now + 10ms, fixture.error),
                "自动锁定排队失败");
        fixture.now += 70ms;
        fixture.transport->incoming.push_back(aisheng_telemetry(/*tracking=*/false, /*servo=*/4, /*mode=*/0));
        require(fixture.driver->tick(fixture.now).has_value(), "0x5F 下发后遥测刷新失败");
        // 连续多次触发开启检测，不得导致 tx_queue_ 无限堆积重复 0x3F。
        for (int i = 0; i < 8; ++i) {
            require(fixture.driver->apply(PodCommand{PodCommandType::EnableDetection}, fixture.now + 10ms,
                                          fixture.error),
                    "重复 EnableDetection 失败");
        }
        int det_on_count = 0;
        for (int step = 0; step < 5; ++step) {
            fixture.now += 60ms;
            fixture.transport->incoming.push_back(aisheng_telemetry(/*tracking=*/false, /*servo=*/4, /*mode=*/0));
            fixture.driver->tick(fixture.now);
        }
        for (const auto& sent : fixture.transport->outgoing) {
            if (sent.size() > 3 && sent[3] == 0x3F) {
                ++det_on_count;
            }
        }
        // AutoLockTarget 1 帧 + EnableDetection 去重后最多 1~2 帧，绝不会发送 9 帧。
        require(det_on_count <= 3, "重复 EnableDetection 未去重导致队列堆积");

        // 遥测超时超过 1s 后，auto_lock_active_ 应自动复位，后续 SetAngles 不再错误前置 0xF5。
        fixture.now += 1500ms;
        fixture.driver->tick(fixture.now);
        fixture.transport->outgoing.clear();
        fixture.now += 100ms;
        fixture.transport->incoming.push_back(aisheng_telemetry(/*tracking=*/false, /*servo=*/4, /*mode=*/0));
        require(fixture.driver->tick(fixture.now).has_value(), "断链恢复后应收到新遥测");
        require(fixture.driver->apply(PodCommand{PodCommandType::SetAngles, 0, 0, 5.0, 10.0}, fixture.now + 10ms,
                                      fixture.error),
                "恢复后 SetAngles 失败");
        require(!fixture.transport->outgoing.empty() && fixture.transport->outgoing.front()[3] == 0x90,
                "遥测超时后 auto_lock_active_ 未复位，错误前置了 0xF5");
    }

    // 2. UDP 传输并发 send() 与 stop() 压力测试：不得挂死、double-set promise 或崩溃。
    {
        const auto local = local_ipv4();
        LocalSocket gateway(local.address);
        std::string error;
        auto transport = make_pod_transport(
            "udp://" + local.text + ":" + std::to_string(ntohs(gateway.address.sin_port)), local.text, error);
        require(transport && transport->start(error), "并发压测 UDP 启动失败");
        std::atomic<bool> stop_flag{false};
        std::vector<std::thread> senders;
        for (int i = 0; i < 4; ++i) {
            senders.emplace_back([&, i]() {
                std::string send_err;
                for (int n = 0; n < 100 && !stop_flag.load(std::memory_order_relaxed); ++n) {
                    transport->send(PodFrame{static_cast<std::uint8_t>(i), static_cast<std::uint8_t>(n)}, send_err);
                }
            });
        }
        std::this_thread::sleep_for(5ms);
        transport->stop();
        stop_flag.store(true, std::memory_order_relaxed);
        for (auto& t : senders) {
            t.join();
        }
        require(!transport->send({0x01}, error), "stop 后 UDP send 应立即返回 false");
        transport->stop();
    }
}

void test_lens_switching_and_auto_wide() {
    // 1. 艾晟 D75 与 D65 建连默认处于长焦且电锁态：自动发单帧 0x53（不发 0x9E），确认窗口内不重复翻转，
    // 超时未变按 1000ms 重试，切至广角后确认停止；断线重连后再次长焦可重新自动切回短焦。
    for (const char* model : {"aisheng-d75", "aisheng-d65"}) {
        DriverFixture fixture(model);
        auto& driver = *fixture.driver;
        auto& transport = *fixture.transport;
        auto now = fixture.now;

        transport.incoming.push_back(aisheng_telemetry(/*locked=*/true, /*mode=*/0, /*target_count=*/0, /*lens=*/2));
        const auto first = driver.tick(now);
        require(first && std::get<std::string>(first->fields.at("活动镜头")) == "长焦",
                "艾晟建连长焦遥测解码失败");
        require_aisheng_command(transport, 0, 0x53, 0, 0, "艾晟建连长焦电锁态应直接发单帧 0x53 且不发 0x9E");

        // 确认窗口内（<1000ms）持续收到长焦遥测，不得再次发送 0x53 导致来回翻转
        for (int step = 1; step <= 4; ++step) {
            transport.incoming.push_back(aisheng_telemetry(true, 0, 0, 2));
            driver.tick(now + std::chrono::milliseconds(step * 200));
        }
        require(transport.outgoing.size() == 1, "艾晟自动切短焦确认窗口内重复发送了 0x53");

        // 超过 1000ms 仍为长焦，应发起第 2 次重试
        transport.incoming.push_back(aisheng_telemetry(true, 0, 0, 2));
        driver.tick(now + 1050ms);
        require_aisheng_command(transport, 1, 0x53, 0, 0, "艾晟自动切短焦超时 1000ms 后未重试 0x53");

        // 收到广角遥测确认完成，后续长焦（如手动或异常切换）前不再自动发 0x53
        transport.incoming.push_back(aisheng_telemetry(true, 0, 0, 1));
        driver.tick(now + 1120ms);
        require(transport.outgoing.size() == 2, "艾晟确认广角后不应再发 0x53");

        // 手动切短焦（已在广角）：幂等不发 0x53
        require(driver.apply(PodCommand{PodCommandType::SwitchToWideLens}, now + 1200ms, fixture.error),
                "艾晟广角态幂等 SwitchToWideLens 失败");
        require(transport.outgoing.size() == 2, "艾晟广角态重复 SwitchToWideLens 不应发送 0x53");

        // 手动切长焦：发 1 帧 0x53；确认窗口内再次下发 SwitchToTeleLens 幂等不重复发 0x53
        require(driver.apply(PodCommand{PodCommandType::SwitchToTeleLens}, now + 1260ms, fixture.error),
                "艾晟手动 SwitchToTeleLens 失败");
        require_aisheng_command(transport, 2, 0x53, 0, 0, "艾晟手动 SwitchToTeleLens 未发送 0x53");
        transport.incoming.push_back(aisheng_telemetry(true, 0, 0, 1));
        driver.tick(now + 1320ms);
        require(driver.apply(PodCommand{PodCommandType::SwitchToTeleLens}, now + 1330ms, fixture.error),
                "艾晟在途切换长焦期间重复 SwitchToTeleLens 失败");
        require(transport.outgoing.size() == 3, "艾晟在途切换长焦期间重复下发不应二次翻转");

        // 遥测确认长焦后，即便硬件自动切回广角（例如大目标触发），机载不得反向发 0x53 抢回长焦
        transport.incoming.push_back(aisheng_telemetry(false, 0, 0, 2));
        driver.tick(now + 1400ms);
        transport.incoming.push_back(aisheng_telemetry(false, 0, 0, 1));
        driver.tick(now + 1500ms);
        require(transport.outgoing.size() == 3, "艾晟硬件自动切广角后机载不应反向发 0x53");

        // 自动锁定激活期间手动切长焦：应先发 0xF5 退出自动锁定，再间隔 >=50ms 发 0x53
        transport.incoming.push_back(aisheng_telemetry(false, 3, 1, 1));
        driver.tick(now + 1600ms);
        const auto auto_begin = transport.outgoing.size();
        require(driver.apply(PodCommand{PodCommandType::SwitchToTeleLens}, now + 1650ms, fixture.error),
                "艾晟自动锁定态 SwitchToTeleLens 失败");
        require_aisheng_command(transport, auto_begin, 0xF5, 0, 0, "艾晟自动锁定态切镜头未前置 0xF5");
        driver.tick(now + 1705ms);
        require_aisheng_command(transport, auto_begin + 1, 0x53, 0, 0, "艾晟前置 0xF5 后未按 >=50ms 间隔发送 0x53");

        // 确认长焦后模拟 TCP 流重置（重连）再收到长焦遥测：应重新自动切回短焦
        transport.incoming.push_back(aisheng_telemetry(true, 0, 0, 2));
        driver.tick(now + 1760ms);
        const auto before_reconnect = transport.outgoing.size();
        transport.stream_reset = true;
        transport.incoming.push_back(aisheng_telemetry(true, 0, 0, 2));
        driver.tick(now + 1850ms);
        require_aisheng_command(transport, before_reconnect, 0x53, 0, 0, "艾晟重连后处于长焦未重新自动切回短焦");

        // 活动镜头未知（lens=0）时手动切镜头必须拒绝
        transport.incoming.push_back(aisheng_telemetry(true, 0, 0, 0));
        driver.tick(now + 1950ms);
        require(!driver.apply(PodCommand{PodCommandType::SwitchToTeleLens}, now + 1960ms, fixture.error) &&
                    fixture.error.find("未知") != std::string::npos,
                "艾晟活动镜头未知时未拒绝手动镜头切换");
    }

    // 2. 艾晟建连自动切短焦达到最大重试上限后停止重试（保持遥测新鲜不触发断流重连）
    {
        DriverFixture fixture("aisheng-d75");
        auto& driver = *fixture.driver;
        auto& transport = *fixture.transport;
        auto now = fixture.now;
        for (int step = 0; step < 30; ++step) {
            transport.incoming.push_back(aisheng_telemetry(true, 0, 0, 2));
            driver.tick(now + std::chrono::milliseconds(step * 250));
        }
        require(transport.outgoing.size() == 5, "艾晟建连自动切短焦未在达到 5 次上限后停止重试");
    }

    // 3. 捷联 A2416A 与中科 D80 不支持长短焦镜头切换
    {
        DriverFixture jielian("jielian_a2416a");
        jielian.transport->incoming.push_back(aisheng_telemetry(true, 0, 0, 1));
        jielian.driver->tick(jielian.now);
        const auto sent_before = jielian.transport->outgoing.size();
        require(!jielian.driver->apply(PodCommand{PodCommandType::SwitchToTeleLens}, jielian.now + 10ms,
                                       jielian.error) &&
                    jielian.error.find("不支持") != std::string::npos &&
                    jielian.transport->outgoing.size() == sent_before,
                "捷联 A2416A 不应支持 SwitchToTeleLens");
        require(!jielian.driver->apply(PodCommand{PodCommandType::SwitchToWideLens}, jielian.now + 20ms,
                                       jielian.error) &&
                    jielian.error.find("不支持") != std::string::npos &&
                    jielian.transport->outgoing.size() == sent_before,
                "捷联 A2416A 不应支持 SwitchToWideLens");

        DriverFixture zhongke("zhongke_d80");
        zhongke.transport->incoming.push_back(zhongke_telemetry());
        zhongke.driver->tick(zhongke.now);
        const auto zk_sent_before = zhongke.transport->outgoing.size();
        require(!zhongke.driver->apply(PodCommand{PodCommandType::SwitchToTeleLens}, zhongke.now + 10ms,
                                       zhongke.error) &&
                    zhongke.error.find("不支持") != std::string::npos &&
                    zhongke.transport->outgoing.size() == zk_sent_before,
                "中科 D80 不应支持 SwitchToTeleLens");
        require(!zhongke.driver->apply(PodCommand{PodCommandType::SwitchToWideLens}, zhongke.now + 20ms,
                                       zhongke.error) &&
                    zhongke.error.find("不支持") != std::string::npos &&
                    zhongke.transport->outgoing.size() == zk_sent_before,
                "中科 D80 不应支持 SwitchToWideLens");
    }
}

}  // namespace

int main() {
    test_motion_limits_from_ini();
    test_driver_hardening_and_transport_concurrency();
    test_aisheng();
    test_aisheng_discrete_commands();
    test_aisheng_auto_lock();
    test_lens_switching_and_auto_wide();
    test_aisheng_stream_framing();
    test_zhongke();
    test_jielian();
    test_jielian_stream_framing();
    test_repeat_send_failure();
    test_valid_frames_are_forwarded();
    test_udp();
    test_tcp();
    test_serial();
    test_rx_notify_immediate_wakeup();
    test_lazy_fields_decoding();
    return 0;
}
