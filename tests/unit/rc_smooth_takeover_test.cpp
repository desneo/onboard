#include <chrono>
#include <iostream>
#include <stdexcept>

#include "flight_control/rc_smooth_takeover.h"

namespace {

using plane::flight_control::RcSmoothTakeoverConfig;
using plane::flight_control::RcSmoothTakeoverDetector;
using plane::flight_control::RcSwitchState;
using plane::flight_control::RcThreePosBand;
using Clock = RcSmoothTakeoverDetector::Clock;
using namespace std::chrono_literals;

void require(bool condition, const char* detail) {
    if (!condition) {
        throw std::runtime_error(detail);
    }
}

void test_disabled_ignores_all_inputs() {
    RcSmoothTakeoverConfig cfg{};
    cfg.enabled = false;
    RcSmoothTakeoverDetector detector(cfg);
    auto now = Clock::now();
    for (const std::uint16_t pwm : {2000U, 2000U, 1000U, 1000U}) {
        now += 100ms;
        const auto obs = detector.observe(8, pwm, now);
        require(!obs.triggered && !obs.state_changed && !obs.band_changed, "关闭开关时不得触发或更新状态");
    }
    require(detector.state() == RcSwitchState::Unknown && detector.band() == RcThreePosBand::Unknown,
            "关闭开关时应保持 Unknown");
}

void test_three_position_switch_baseline_hysteresis_and_debounce() {
    RcSmoothTakeoverConfig cfg{};
    cfg.enabled = true;
    cfg.channel = 7;
    cfg.high_us = 1700;
    cfg.low_us = 1300;
    cfg.debounce_ms = 60;
    RcSmoothTakeoverDetector detector(cfg);

    auto now = Clock::now();

    // 1) 建连首帧直接为低位 1000 us：去抖满 60 ms 仅建立基线，不得触发
    auto obs = detector.observe(8, 1000, now);
    require(!obs.triggered && !obs.state_changed && !obs.baseline_established, "未满去抖窗不应建基线");
    now += 60ms;
    obs = detector.observe(8, 1000, now);
    require(!obs.triggered && obs.baseline_established && obs.state_changed && obs.band_changed &&
                obs.current == RcSwitchState::Inactive && obs.current_band == RcThreePosBand::Low,
            "首帧低位满去抖窗应仅建立 Inactive/Low 基线且不触发");

    // 2) 拨到中位 1500 us：满 60 ms 仅三段档位变化（便于地面调试日志），逻辑态保持 Inactive
    now += 50ms;
    require(!detector.observe(8, 1500, now).band_changed, "中位首帧未满去抖窗");
    now += 60ms;
    obs = detector.observe(8, 1500, now);
    require(!obs.triggered && !obs.state_changed && obs.band_changed &&
                obs.previous_band == RcThreePosBand::Low && obs.current_band == RcThreePosBand::Mid &&
                obs.current == RcSwitchState::Inactive,
            "中位应更新三段档位日志且保持原逻辑态");

    // 3) 拨到高位 2000 us：满 60 ms 武装为 Active(1)，不触发
    now += 50ms;
    require(!detector.observe(8, 2000, now).state_changed, "高位首帧未满去抖窗");
    now += 60ms;
    obs = detector.observe(8, 2000, now);
    require(!obs.triggered && obs.state_changed && obs.band_changed &&
                obs.previous == RcSwitchState::Inactive && obs.current == RcSwitchState::Active &&
                obs.current_band == RcThreePosBand::High,
            "拨至高位应武装为 Active(1) 且不触发");

    // 4) 从高位拨到中位 1500 us（死区）：档位 High->Mid，但逻辑态保持 Active(1) 不触发
    now += 50ms;
    detector.observe(8, 1500, now);
    now += 60ms;
    obs = detector.observe(8, 1500, now);
    require(!obs.triggered && !obs.state_changed && obs.band_changed &&
                obs.previous_band == RcThreePosBand::High && obs.current_band == RcThreePosBand::Mid &&
                obs.current == RcSwitchState::Active,
            "high=1700/low=1300 时中位应保持 Active(1) 且记录 High->Mid 档位变化");

    // 5) 短暂低位毛刺（30 ms 后回弹至中位）：必须被去抖滤除
    now += 50ms;
    require(!detector.observe(8, 1000, now).triggered, "低位毛刺首帧不应触发");
    now += 30ms;
    require(!detector.observe(8, 1000, now).triggered, "未满 60 ms 不应触发");
    now += 20ms;
    require(!detector.observe(8, 1500, now).triggered, "回弹至中位应清除去抖候选");

    // 6) 稳定拨到底部低位 1000 us 满 60 ms：触发唯一一次 1->0 下降沿
    now += 50ms;
    require(!detector.observe(8, 1000, now).triggered, "正式拨至低位首帧等待去抖");
    now += 60ms;
    obs = detector.observe(8, 1000, now);
    require(obs.triggered && obs.state_changed && obs.band_changed &&
                obs.previous == RcSwitchState::Active && obs.current == RcSwitchState::Inactive &&
                obs.current_band == RcThreePosBand::Low && obs.pwm_us == 1000,
            "稳定 1->0 下降沿必须触发一次");

    // 7) 持续停留在低位不重复触发
    for (int i = 0; i < 5; ++i) {
        now += 50ms;
        obs = detector.observe(8, 1000, now);
        require(!obs.triggered && !obs.state_changed && !obs.band_changed, "停留低位不得重复触发");
    }

    // 8) 拨回高位再拨回低位可再次触发
    now += 50ms;
    detector.observe(8, 1950, now);
    now += 60ms;
    require(detector.observe(8, 1950, now).current == RcSwitchState::Active, "再次拨回高位应重新武装");
    now += 50ms;
    detector.observe(8, 1050, now);
    now += 60ms;
    require(detector.observe(8, 1050, now).triggered, "重新武装后再次 1->0 应再次触发");
}

void test_mid_trigger_threshold_mode() {
    RcSmoothTakeoverConfig cfg{};
    cfg.enabled = true;
    cfg.channel = 7;
    cfg.high_us = 1700;
    cfg.low_us = 1600;
    cfg.debounce_ms = 60;
    RcSmoothTakeoverDetector detector(cfg);

    auto now = Clock::now();
    detector.observe(8, 2000, now);
    now += 60ms;
    require(detector.observe(8, 2000, now).current == RcSwitchState::Active, "高位建基线应为 Active");

    now += 50ms;
    detector.observe(8, 1500, now);
    now += 60ms;
    const auto obs = detector.observe(8, 1500, now);
    require(obs.triggered && obs.current == RcSwitchState::Inactive && obs.current_band == RcThreePosBand::Mid,
            "low_us=1600 时拨至中位 1500 us 应触发 1->0");
}

void test_invalid_frames_and_signal_or_link_reset() {
    RcSmoothTakeoverConfig cfg{};
    cfg.enabled = true;
    cfg.channel = 7;
    cfg.high_us = 1700;
    cfg.low_us = 1300;
    cfg.debounce_ms = 60;
    RcSmoothTakeoverDetector detector(cfg);

    auto now = Clock::now();
    detector.observe(8, 2000, now);
    now += 60ms;
    require(detector.observe(8, 2000, now).current == RcSwitchState::Active, "应已建立 Active 基线");

    // 无效帧（chancount 不足、0、65535、越界）不得触发或破坏稳态，且应打断正在进行的低位去抖
    now += 50ms;
    require(!detector.observe(8, 1000, now).triggered, "开始低位去抖");
    for (const auto& [chancount, pwm] :
         {std::pair<std::uint8_t, std::uint16_t>{0, 1000}, std::pair<std::uint8_t, std::uint16_t>{6, 1000},
          std::pair<std::uint8_t, std::uint16_t>{8, 0}, std::pair<std::uint8_t, std::uint16_t>{8, 65535},
          std::pair<std::uint8_t, std::uint16_t>{8, 799}, std::pair<std::uint8_t, std::uint16_t>{8, 2201}}) {
        now += 30ms;
        const auto obs = detector.observe(chancount, pwm, now);
        require(!obs.triggered && !obs.state_changed && detector.state() == RcSwitchState::Active,
                "无效 RC 帧不得触发或改变已确认稳态");
    }

    // RC 丢控复位基线后，即使恢复帧为低位 1000 us，也不得误触发
    detector.reset_signal();
    require(detector.state() == RcSwitchState::Unknown, "reset_signal 应清空稳态");
    now += 50ms;
    detector.observe(8, 1000, now);
    now += 60ms;
    auto obs = detector.observe(8, 1000, now);
    require(!obs.triggered && obs.baseline_established && obs.current == RcSwitchState::Inactive,
            "RC 丢控恢复后收到低位仅应重建基线，严禁误触发");

    // 断链重连同理
    now += 50ms;
    detector.observe(8, 2000, now);
    now += 60ms;
    require(detector.observe(8, 2000, now).current == RcSwitchState::Active, "恢复后拨回高位应武装");
    detector.reset_link();
    now += 50ms;
    detector.observe(8, 1000, now);
    now += 60ms;
    obs = detector.observe(8, 1000, now);
    require(!obs.triggered && obs.baseline_established && obs.current == RcSwitchState::Inactive,
            "飞控断链重连后收到低位仅应重建基线，严禁误触发");
}

}  // namespace

int main() {
    try {
        test_disabled_ignores_all_inputs();
        test_three_position_switch_baseline_hysteresis_and_debounce();
        test_mid_trigger_threshold_mode();
        test_invalid_frames_and_signal_or_link_reset();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
