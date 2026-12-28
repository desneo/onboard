#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "flight_control/smooth_brake.h"

namespace {

using plane::flight_control::OwnMotionState;
using plane::flight_control::SmoothBrakeConfig;
using plane::flight_control::SmoothBrakeController;
using Clock = SmoothBrakeController::Clock;

void require(bool cond, const char* msg) {
    if (!cond) {
        throw std::runtime_error(msg);
    }
}

OwnMotionState make_motion(double vn, double ve, double vd, double roll, double pitch, double yaw = 90.0) {
    OwnMotionState m{};
    m.connected = true;
    m.in_air = true;
    m.position_valid = true;
    m.vn_m_s = vn;
    m.ve_m_s = ve;
    m.vd_m_s = vd;
    m.roll_deg = roll;
    m.pitch_deg = pitch;
    m.yaw_deg = yaw;
    m.receive_time_s = 123.45;
    return m;
}

void test_low_speed_and_invalid_telemetry_bypass() {
    SmoothBrakeConfig cfg{};
    SmoothBrakeController ctrl(cfg);

    // 低速平飞直接跳过（0 ms 直通 Hold）。
    require(!ctrl.needs_brake(make_motion(6.0, 5.0, 1.0, 10.0, -8.0)), "低速平飞不应触发缓减速");
    require(!ctrl.needs_brake(make_motion(8.0, 0.0, 2.5, 18.0, 18.0)), "恰好位于进入阈值边界不应触发缓减速");

    // 任一维度越阈即触发。
    require(ctrl.needs_brake(make_motion(8.1, 0.0, 0.0, 0.0, 0.0)), "水平超阈应触发缓减速");
    require(ctrl.needs_brake(make_motion(0.0, 0.0, 2.6, 0.0, 0.0)), "垂向超阈应触发缓减速");
    require(ctrl.needs_brake(make_motion(0.0, 0.0, 0.0, 0.0, -18.5)), "倾角超阈应触发缓减速");

    // 地面、断连、无有效遥测或 NaN 均不触发。
    auto on_ground = make_motion(20.0, 0.0, 0.0, 30.0, 0.0);
    on_ground.in_air = false;
    require(!ctrl.needs_brake(on_ground), "不在空中不应触发缓减速");

    auto disconnected = make_motion(20.0, 0.0, 0.0, 30.0, 0.0);
    disconnected.connected = false;
    require(!ctrl.needs_brake(disconnected), "断连不应触发缓减速");

    auto no_rx = make_motion(20.0, 0.0, 0.0, 30.0, 0.0);
    no_rx.receive_time_s = 0.0;
    require(!ctrl.needs_brake(no_rx), "未收到运动遥测不应触发缓减速");

    auto nan_vel = make_motion(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0, 0.0);
    require(!ctrl.needs_brake(nan_vel), "NaN 速度不应触发缓减速");
}

void test_high_speed_ramp_clamping_and_settle() {
    SmoothBrakeConfig cfg{};
    cfg.decel_xy_m_s2 = 3.0;
    cfg.decel_descent_m_s2 = 3.0;
    cfg.decel_climb_m_s2 = 2.0;
    cfg.velocity_lead_cap_m_s = 2.5;
    cfg.settle_ms = 200;
    SmoothBrakeController ctrl(cfg);

    auto now = Clock::now();
    const auto init = make_motion(20.0, 0.0, 6.0, 5.0, -35.0, 123.0);
    require(ctrl.needs_brake(init), "20 m/s 俯冲应触发缓减速");
    ctrl.reset(init, now);

    // 首拍 dt=0：速度环误差应为 0（平滑衔接，不跳变），航向保持初始 123 deg。
    auto r0 = ctrl.step(init, 0.0, now);
    require(!r0.settled && !r0.timed_out && !r0.telemetry_invalid, "首拍不应提前结束");
    require(std::abs(r0.setpoint.north_m_s - 20.0) < 1e-6 && std::abs(r0.setpoint.down_m_s - 6.0) < 1e-6 &&
                std::abs(r0.setpoint.yaw_deg - 123.0) < 1e-6,
            "首拍应与当前速度一致并保持航向");

    // 顺风大惯性场景：经过 20 拍（1.0 s），假设飞机实际只掉到 19.5 m/s，斜坡必须受 v_lead_cap=2.5 限制，
    // 绝不允许把目标速度拉低到 17.0 m/s 以下导致速度环误差拉爆倾角。
    for (int i = 0; i < 20; ++i) {
        now += std::chrono::milliseconds(50);
        auto r = ctrl.step(make_motion(19.5, 0.0, 5.5, 4.0, -18.0, 130.0), 0.05, now);
        require(r.setpoint.north_m_s >= 19.5 - 2.5 - 1e-6 && r.setpoint.north_m_s <= 19.5 + 1e-6,
                "顺风/大惯性时下钳位必须将水平速度误差封顶在 v_lead_cap 内");
        require(r.setpoint.down_m_s >= 5.5 - 2.5 - 1e-6 && r.setpoint.down_m_s <= 5.5 + 1e-6,
                "垂向减速误差也必须受 v_lead_cap 封顶");
        require(std::abs(r.setpoint.yaw_deg - 123.0) < 1e-6, "减速过程应锁定初始航向");
    }

    // 强风阻场景：飞机实际速度突然掉到 10.0 m/s（远低于此前斜坡 ~17 m/s），
    // 上钳位必须立即压到 <= 10.0 m/s，绝不反向往前推油门加速。
    now += std::chrono::milliseconds(50);
    auto r_drag = ctrl.step(make_motion(10.0, 0.0, 0.1, 2.0, 5.0, 123.0), 0.05, now);
    require(r_drag.setpoint.north_m_s <= 10.0 - 0.15 + 1e-6 && r_drag.setpoint.north_m_s >= 7.5 - 1e-6,
            "强风阻掉速快于斜坡时必须立即上钳位，禁止反向加速");
    require(std::abs(r_drag.setpoint.down_m_s) < 1e-6, "垂向速度进入死区后应输出 0 稳高");

    // 达标但未满 settle_ms（200 ms）：不应提前 settled；中途一次抖动需重置去抖计时。
    now += std::chrono::milliseconds(50);
    auto r_low1 = ctrl.step(make_motion(4.5, 0.5, 0.4, 6.0, 8.0, 123.0), 0.05, now);
    require(!r_low1.settled, "首次满足退出阈值不应立刻结束");

    now += std::chrono::milliseconds(150);
    auto r_low2 = ctrl.step(make_motion(4.5, 0.5, 0.4, 6.0, 8.0, 123.0), 0.15, now);
    require(!r_low2.settled, "未满 200 ms 去抖窗口不应结束");

    // 倾角短暂超过 12 deg 打断去抖。
    now += std::chrono::milliseconds(50);
    auto r_glitch = ctrl.step(make_motion(3.0, 0.0, 0.2, 13.0, 3.0, 123.0), 0.05, now);
    require(!r_glitch.settled, "倾角抖动应重置稳定去抖计时");

    // 重新连续稳定 200 ms 后确认达标。
    now += std::chrono::milliseconds(50);
    require(!ctrl.step(make_motion(3.0, 0.0, 0.2, 5.0, 5.0, 123.0), 0.05, now).settled, "重置后首拍未满去抖窗");
    now += std::chrono::milliseconds(200);
    auto r_done = ctrl.step(make_motion(2.8, 0.2, -0.1, 4.0, 4.0, 123.0), 0.2, now);
    require(r_done.settled && !r_done.timed_out, "连续稳定满 200 ms 后应判定达标");
}

void test_adaptive_lead_cap_for_high_decel() {
    SmoothBrakeConfig cfg{};  // 默认 decel_xy=5.5 -> lead_cap=4.125, decel_descent=4.0 -> 3.0, decel_climb=2.0 -> 1.5
    {
        SmoothBrakeController ctrl(cfg);
        auto now = Clock::now();
        ctrl.reset(make_motion(40.0, 0.0, 10.0, 0.0, -45.0), now);
        // 1.5 s 内假设大惯性速度不变，斜坡被自适应领跑上限精准钳位在 40 - 4.125 = 35.875 与 10 - 3.0 = 7.0。
        for (int i = 0; i < 30; ++i) {
            now += std::chrono::milliseconds(50);
            auto r = ctrl.step(make_motion(40.0, 0.0, 10.0, 0.0, -30.0), 0.05, now);
            require(r.setpoint.north_m_s >= 40.0 - 4.125 - 1e-6 && r.setpoint.north_m_s <= 40.0 + 1e-6,
                    "5.5 m/s^2 默认减速度下自适应水平领跑上限应为 4.125 m/s");
            require(r.setpoint.down_m_s >= 10.0 - 3.0 - 1e-6 && r.setpoint.down_m_s <= 10.0 + 1e-6,
                    "4.0 m/s^2 默认下降刹车减速度下自适应领跑上限应为 3.0 m/s");
        }
        now += std::chrono::milliseconds(50);
        auto r_final = ctrl.step(make_motion(40.0, 0.0, 10.0, 0.0, -30.0), 0.05, now);
        require(std::abs(r_final.setpoint.north_m_s - (40.0 - 4.125)) < 1e-6, "水平斜坡应饱和在自适应领跑下限");
        require(std::abs(r_final.setpoint.down_m_s - (10.0 - 3.0)) < 1e-6, "下降斜坡应饱和在自适应领跑下限");
    }

    // 爬升刹车（vd < 0）按 decel_climb=2.0 m/s^2 温和收油门，自适应领跑上限为 1.5 m/s。
    {
        SmoothBrakeController ctrl(cfg);
        auto now = Clock::now();
        ctrl.reset(make_motion(0.0, 0.0, -10.0, 0.0, 0.0), now);
        now += std::chrono::milliseconds(50);
        auto r_step1 = ctrl.step(make_motion(0.0, 0.0, -10.0, 0.0, 0.0), 0.05, now);
        require(std::abs(r_step1.setpoint.down_m_s - (-9.9)) < 1e-6,
                "爬升首拍（50 ms）应按 decel_climb=2.0 m/s^2 变化 0.1 m/s");
        for (int i = 0; i < 30; ++i) {
            now += std::chrono::milliseconds(50);
            auto r = ctrl.step(make_motion(0.0, 0.0, -10.0, 0.0, 0.0), 0.05, now);
            require(r.setpoint.down_m_s <= -10.0 + 1.5 + 1e-6 && r.setpoint.down_m_s >= -10.0 - 1e-6,
                    "2.0 m/s^2 默认爬升刹车减速度下自适应领跑上限应为 1.5 m/s");
        }
        now += std::chrono::milliseconds(50);
        auto r_climb_sat = ctrl.step(make_motion(0.0, 0.0, -10.0, 0.0, 0.0), 0.05, now);
        require(std::abs(r_climb_sat.setpoint.down_m_s - (-8.5)) < 1e-6, "爬升斜坡应饱和在自适应领跑上限 -8.5 m/s");
    }
}

void test_timeout_and_telemetry_loss() {
    SmoothBrakeConfig cfg{};
    cfg.max_duration_ms = 500;
    SmoothBrakeController ctrl(cfg);

    auto now = Clock::now();
    ctrl.reset(make_motion(15.0, 0.0, 0.0, 0.0, -20.0), now);

    now += std::chrono::milliseconds(450);
    require(!ctrl.step(make_motion(12.0, 0.0, 0.0, 0.0, -15.0), 0.05, now).timed_out, "未到最大时长不应超时");

    now += std::chrono::milliseconds(50);
    auto r_to = ctrl.step(make_motion(12.0, 0.0, 0.0, 0.0, -15.0), 0.05, now);
    require(r_to.timed_out && !r_to.settled, "达到最大保护时长应触发超时兜底");

    auto lost = make_motion(10.0, 0.0, 0.0, 0.0, 0.0);
    lost.connected = false;
    require(ctrl.step(lost, 0.05, now).telemetry_invalid, "断连遥测应标记 telemetry_invalid");
}

}  // namespace

int main() {
    try {
        test_low_speed_and_invalid_telemetry_bypass();
        test_high_speed_ramp_clamping_and_settle();
        test_adaptive_lead_cap_for_high_decel();
        test_timeout_and_telemetry_loss();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
