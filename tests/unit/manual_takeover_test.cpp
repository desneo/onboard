#include "flight_control/manual_takeover.h"
#include "flight_control/px4_flight_mode.h"

#include <cstdint>
#include <iostream>
#include <stdexcept>

namespace {

using plane::flight_control::ManualTakeover;
using Mode = ManualTakeover::Mode;
using Action = ManualTakeover::Action;
using namespace std::chrono_literals;

constexpr ManualTakeover::Clock::time_point kStart{};

void require(bool condition, const char* detail) {
    if (!condition) {
        throw std::runtime_error(detail);
    }
}

void position_baseline_and_rapid_switches() {
    ManualTakeover detector;
    detector.observe(Mode::Posctl, {}, kStart);
    detector.start();
    require(!detector.observe(Mode::Posctl, {}, kStart).takeover, "飞前 Position 应允许执行任务");
    require(!detector.observe(Mode::Offboard, {}, kStart + 50ms).takeover, "进入 Offboard 不应中止");
    auto result = detector.observe(Mode::Hold, {}, kStart + 100ms);
    require(result.takeover == Mode::Hold && result.previous == Mode::Offboard,
            "Offboard 非预期进入 Loiter 应立即中止");
    require(!detector.observe(Mode::Stabilized, {}, kStart + 150ms).takeover, "快速切换不得重复中止");
    require(!detector.observe(Mode::Posctl, {}, kStart + 200ms).takeover, "拨回 Position 不得重复中止");

    detector.finish();
    detector.start();
    require(!detector.observe(Mode::Posctl, {}, kStart + 250ms).takeover, "新任务应接受接管后的 Position 基线");
    detector.observe(Mode::Mission, {}, kStart + 300ms);
    result = detector.observe(Mode::Posctl, {}, kStart + 350ms);
    require(result.takeover == Mode::Posctl && result.previous == Mode::Mission,
            "新任务中再进入 Position 应再次接管");
}

void hold_completed_mission_and_expiry() {
    ManualTakeover detector;
    detector.observe(Mode::Posctl, {}, kStart);
    detector.start();
    detector.expect(Action::Mission);
    detector.observe(Mode::Mission, {}, kStart + 50ms);
    auto result = detector.observe(Mode::Hold, {}, kStart + 100ms);
    require(result.pending && !result.takeover && detector.deadline() == kStart + 1300ms,
            "航点完成证据可晚于 Hold，核对期间应暂停下发");
    result = detector.update({true}, kStart + 650ms);
    require(!result.pending && !result.takeover, "本次航点完成后正常进入 Hold 不应中止");

    detector.expect(Action::Mission);
    detector.observe(Mode::Mission, {}, kStart + 700ms);
    require(detector.observe(Mode::Hold, {}, kStart + 750ms).pending, "新航线需要本次航点完成证据");
    require(detector.observe(Mode::Mission, {}, kStart + 800ms).pending,
            "快速拨回后应继续核对首次 Loiter 是否正常");
    result = detector.update({}, kStart + 1950ms);
    require(result.takeover == Mode::Hold && result.previous == Mode::Mission && !result.pending,
            "核对超时应保留首次 Mission 到 Hold 的模式，不能被快速拨回覆盖");
    require(!detector.observe(Mode::Hold, {}, kStart + 2000ms).takeover,
            "核对超时接管后不得重复中止");
}

void pilot_mode_overrides_pending_hold() {
    ManualTakeover detector;
    detector.observe(Mode::Mission, {}, kStart);
    detector.start();
    detector.expect(Action::Mission);
    require(detector.observe(Mode::Hold, {}, kStart + 50ms).pending, "应先核对本次航点是否完成");
    auto result = detector.observe(Mode::Stabilized, {}, kStart + 100ms);
    require(result.takeover == Mode::Stabilized && result.previous == Mode::Hold && !result.pending,
            "核对期间切到 Stabilized 必须立即中止并记录 Hold 到 Stabilized");
    require(!detector.update({true}, kStart + 150ms).takeover, "迟到的航点状态不得影响接管");
}

void failed_action_preserves_pending_hold_transition() {
    ManualTakeover detector;
    detector.observe(Mode::Mission, {}, kStart);
    detector.start();
    detector.expect(Action::Mission);
    require(detector.observe(Mode::Hold, {}, kStart + 50ms).pending, "应先核对本次航点是否完成");
    detector.observe(Mode::ReturnToLaunch, {}, kStart + 100ms);
    detector.action_failed(Action::Mission);
    const auto result = detector.update({true}, kStart + 150ms);
    require(result.takeover == Mode::Hold && result.previous == Mode::Mission && !result.pending,
            "航点动作失败后应立即按首次 Mission 到 Hold 接管，不被后续返航模式覆盖");
}

void allow_owned_hold_and_takeoff_handoff() {
    ManualTakeover detector;
    detector.observe(Mode::Posctl, {}, kStart);
    detector.start();
    detector.expect(Action::Hold, kStart);
    require(!detector.observe(Mode::Hold, {}, kStart + 50ms).takeover, "机载主动 Hold 应正常完成");
    detector.finish();
    detector.start();
    detector.expect(Action::Takeoff);
    detector.observe(Mode::Takeoff, {}, kStart + 100ms);
    const auto result = detector.observe(Mode::Hold, {}, kStart + 200ms);
    require(!result.pending && !result.takeover, "起飞结束切回 Hold 属于正常交接，不得暂停或中止");
    require(!detector.observe(Mode::Offboard, {}, kStart + 350ms).takeover, "起飞交接后应能进入 Offboard");

    detector.finish();
    detector.start();
    detector.expect(Action::Takeoff);
    detector.observe(Mode::Takeoff, {}, kStart + 400ms);
    detector.observe(Mode::Offboard, {}, kStart + 500ms);
    require(!detector.observe(Mode::Hold, {}, kStart + 550ms).takeover, "起飞完成覆盖首次 Offboard 时应允许交接");
    detector.observe(Mode::Offboard, {}, kStart + 600ms);
    require(detector.observe(Mode::Hold, {}, kStart + 650ms).takeover == Mode::Hold,
            "起飞正常 Hold 只应豁免一次");

    detector.finish();
    detector.start();
    detector.expect(Action::Takeoff);
    detector.observe(Mode::Takeoff, {}, kStart + 700ms);
    detector.observe(Mode::Offboard, {}, kStart + 750ms);
    require(detector.observe(Mode::Hold, {}, kStart + 1750ms).takeover == Mode::Hold,
            "起飞交接结束后应及时恢复对非预期 Loiter 的检测");
}

void unrelated_and_reconnected_modes() {
    ManualTakeover detector;
    detector.start();
    require(!detector.observe(Mode::Posctl, {}, kStart).takeover, "首个有效模式只建立基线");
    detector.expect(Action::ReturnToLaunch, kStart + 25ms);
    detector.observe(Mode::ReturnToLaunch, {}, kStart + 50ms);
    require(!detector.observe(Mode::Land, {}, kStart + 100ms).takeover, "机载主动返航期间自动切降落无需中止");
    detector.reset_link();
    require(!detector.observe(Mode::Stabilized, {}, kStart + 150ms).takeover, "重连首帧只建立基线");
    detector.observe(Mode::Unknown, {}, kStart + 200ms);
    const auto result = detector.observe(Mode::Posctl, {}, kStart + 250ms);
    require(result.takeover == Mode::Posctl && result.previous == Mode::Stabilized,
            "Unknown 不应遮蔽两个有效模式间的切换或覆盖前序模式");
}

void extended_rc_modes_and_offboard_confirm() {
    // 1) Altctl / Manual / Acro / Rattitude / 非主动 RTL & Land 在 Offboard/E2e 下均触发接管
    for (const Mode rc_mode :
         {Mode::Altctl, Mode::Manual, Mode::Acro, Mode::Rattitude, Mode::ReturnToLaunch, Mode::Land, Mode::Hold}) {
        ManualTakeover detector;
        detector.observe(Mode::Posctl, {}, kStart);
        detector.start();
        detector.expect(Action::Offboard, kStart + 10ms);
        require(!detector.observe(Mode::Offboard, {}, kStart + 50ms).takeover, "正常确认进入 Offboard 不应中止");
        require(!detector.deadline().has_value(), "观测到 Offboard 后应清除启动确认超时");
        const auto result = detector.observe(rc_mode, {}, kStart + 100ms);
        require(result.takeover == rc_mode && result.previous == Mode::Offboard,
                "Offboard 中切入遥控器模式或非主动 RTL/Land 必须立即判定接管");
    }

    // 2) 1 Hz HEARTBEAT 盲区同模式往返（Posctl -> Offboard 被漏采 -> 回到 Posctl）：1500 ms 确认兜底
    {
        ManualTakeover detector;
        detector.observe(Mode::Posctl, {}, kStart);
        detector.start();
        detector.expect(Action::Offboard, kStart + 100ms);
        require(detector.deadline() == kStart + 1600ms, "未处于 Offboard 时应设置 1500 ms 启动确认窗口");
        require(!detector.update({}, kStart + 1599ms).takeover, "确认窗口到期前不应误判接管");
        const auto result = detector.update({}, kStart + 1600ms);
        require(result.takeover == Mode::Posctl && result.previous == Mode::Offboard,
                "Offboard 启动确认超时仍停留在原模式应触发接管兜底");
        require(!detector.deadline().has_value(), "接管触发后应清除确认窗口");
    }

    // 3) Offboard 确认窗口内若机载主动退出（expect(Action::Hold)），清除确认窗口不误判
    {
        ManualTakeover detector;
        detector.observe(Mode::Posctl, {}, kStart);
        detector.start();
        detector.expect(Action::Offboard, kStart + 100ms);
        require(detector.deadline().has_value(), "应设置 Offboard 确认窗口");
        detector.expect(Action::Hold, kStart + 300ms);
        require(!detector.deadline().has_value(), "机载主动 Hold 应清除 Offboard 确认窗口");
        require(!detector.update({}, kStart + 2000ms).takeover, "主动退出后不应触发 Offboard 确认超时");
    }

    // 4) Mission 期间切入 RTL/Land 不由 ManualTakeover 抢占，交由 MissionNode 带 STATUSTEXT 判败
    {
        ManualTakeover detector;
        detector.observe(Mode::Hold, {}, kStart);
        detector.start();
        detector.expect(Action::Mission, kStart + 10ms);
        detector.observe(Mode::Mission, {}, kStart + 50ms);
        require(!detector.observe(Mode::ReturnToLaunch, {}, kStart + 100ms).takeover,
                "Mission 期间飞控 Failsafe 切入 RTL 不应被 ManualTakeover 抢占");
        require(!detector.observe(Mode::Land, {}, kStart + 150ms).takeover,
                "Mission 期间飞控 Failsafe 切入 Land 不应被 ManualTakeover 抢占");
    }
}

void delayed_owned_hold_after_replacement() {
    ManualTakeover detector;
    detector.observe(Mode::Offboard, {}, kStart);
    detector.start();
    detector.expect(Action::Hold, kStart);
    detector.finish();
    detector.start();
    require(!detector.observe(Mode::Hold, {}, kStart + 200ms).takeover, "旧执行主动 Hold 的迟到遥测应正常处理");
    detector.observe(Mode::Offboard, {}, kStart + 300ms);
    require(detector.observe(Mode::Hold, {}, kStart + 400ms).takeover == Mode::Hold,
            "旧执行主动 Hold 只应匹配一次");
}

constexpr std::uint32_t make_px4_custom_mode(std::uint8_t main_mode, std::uint8_t sub_mode = 0) {
    return (static_cast<std::uint32_t>(main_mode) << 16U) | (static_cast<std::uint32_t>(sub_mode) << 24U);
}

void px4_custom_mode_decode_coverage() {
    using plane::flight_control::decode_px4_custom_mode;
    require(decode_px4_custom_mode(make_px4_custom_mode(1)) == Mode::Manual, "PX4 Manual 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(2)) == Mode::Altctl, "PX4 Altctl 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(3)) == Mode::Posctl, "PX4 Posctl 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(4, 1)) == Mode::Ready, "PX4 Auto Ready 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(4, 2)) == Mode::Takeoff, "PX4 Auto Takeoff 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(4, 3)) == Mode::Hold, "PX4 Auto Hold 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(4, 4)) == Mode::Mission, "PX4 Auto Mission 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(4, 5)) == Mode::ReturnToLaunch, "PX4 Auto RTL 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(4, 6)) == Mode::Land, "PX4 Auto Land 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(4, 8)) == Mode::FollowMe, "PX4 Auto FollowMe 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(4, 9)) == Mode::Land, "PX4 Auto PrecLand 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(4, 10)) == Mode::Takeoff, "PX4 VTOL Takeoff 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(4, 99)) == Mode::Unknown, "PX4 未知 Auto 子模式应为 Unknown");
    require(decode_px4_custom_mode(make_px4_custom_mode(5)) == Mode::Acro, "PX4 Acro 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(6)) == Mode::Offboard, "PX4 Offboard 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(7)) == Mode::Stabilized, "PX4 Stabilized 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(8)) == Mode::Rattitude, "PX4 Rattitude 解码错误");
    require(decode_px4_custom_mode(make_px4_custom_mode(0)) == Mode::Unknown, "PX4 未知主模式应为 Unknown");
    require(decode_px4_custom_mode(make_px4_custom_mode(9)) == Mode::Unknown, "PX4 未定义主模式应为 Unknown");
    // 低 16 位保留位非零不影响解码
    require(decode_px4_custom_mode(make_px4_custom_mode(4, 4) | 0x1234U) == Mode::Mission,
            "PX4 reserved 低位不应影响 custom_mode 解码");
}

}  // namespace

int main() {
    try {
        position_baseline_and_rapid_switches();
        hold_completed_mission_and_expiry();
        pilot_mode_overrides_pending_hold();
        failed_action_preserves_pending_hold_transition();
        allow_owned_hold_and_takeoff_handoff();
        unrelated_and_reconnected_modes();
        extended_rc_modes_and_offboard_confirm();
        delayed_owned_hold_after_replacement();
        px4_custom_mode_decode_coverage();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
