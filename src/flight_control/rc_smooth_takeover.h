#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string_view>

namespace plane::flight_control {

/// 遥控器平滑接管开关逻辑态：Active 对应 1（允许/武装），Inactive 对应 0（关闭/触发平滑退出）。
enum class RcSwitchState { Unknown, Active, Inactive };

/// 三段式开关物理档位，供地面调试日志直观输出当前拨杆位置。
enum class RcThreePosBand { Unknown, Low, Mid, High };

inline constexpr std::string_view rc_switch_state_text(RcSwitchState state) {
    switch (state) {
        case RcSwitchState::Active:
            return "1";
        case RcSwitchState::Inactive:
            return "0";
        case RcSwitchState::Unknown:
            return "Unknown";
    }
    return "Unknown";
}

inline constexpr std::string_view rc_three_pos_band_text(RcThreePosBand band) {
    switch (band) {
        case RcThreePosBand::Low:
            return "Low";
        case RcThreePosBand::Mid:
            return "Mid";
        case RcThreePosBand::High:
            return "High";
        case RcThreePosBand::Unknown:
            return "Unknown";
    }
    return "Unknown";
}

/// 遥控器安全平滑接管通道配置（来源于 config/plane.ini [flight_control]）。
struct RcSmoothTakeoverConfig {
    bool enabled = false;
    int channel = 7;      ///< 1..18 对应 MAVLink RC_CHANNELS 通道号
    int high_us = 1700;   ///< 逻辑 1 判定下限（μs）
    int low_us = 1300;    ///< 逻辑 0 判定上限（μs），须严格小于 high_us
    int debounce_ms = 60; ///< 稳态去抖时长（ms）
};

/// 遥控器通道 1→0 下降沿检测器：
/// - 过滤 RC 掉线/无效通道值（chancount 不足、0、65535 及 [800, 2200] 范围外）；
/// - 建连/重连或 RC 丢控恢复后的首个稳定值仅建立基线，绝不误触发；
/// - 使用施密特滞回与去抖窗口消除开关抖动，仅在 Active(1) → Inactive(0) 稳定跃迁时触发一次；
/// - 同步追踪三段物理档位（Low/Mid/High）变化，便于地面实测调试。
class RcSmoothTakeoverDetector {
   public:
    using Clock = std::chrono::steady_clock;

    struct Observation {
        bool triggered = false;
        bool state_changed = false;
        bool band_changed = false;
        bool baseline_established = false;
        RcSwitchState previous = RcSwitchState::Unknown;
        RcSwitchState current = RcSwitchState::Unknown;
        RcThreePosBand previous_band = RcThreePosBand::Unknown;
        RcThreePosBand current_band = RcThreePosBand::Unknown;
        std::uint16_t pwm_us = 0;
    };

    explicit RcSmoothTakeoverDetector(const RcSmoothTakeoverConfig& config = {}) : config_(config) {}

    Observation observe(std::uint8_t chancount, std::uint16_t raw_pwm_us, Clock::time_point now) {
        Observation result{};
        result.previous = state_;
        result.current = state_;
        result.previous_band = band_;
        result.current_band = band_;
        result.pwm_us = raw_pwm_us;

        if (!config_.enabled || config_.channel < 1 || config_.channel > 18 ||
            config_.low_us >= config_.high_us || chancount < static_cast<std::uint8_t>(config_.channel) ||
            raw_pwm_us < kMinValidPwmUs || raw_pwm_us > kMaxValidPwmUs) {
            clear_pending();
            return result;
        }

        const bool had_any_baseline = state_ != RcSwitchState::Unknown || band_ != RcThreePosBand::Unknown;

        if (const auto sample_band = classify_band(raw_pwm_us)) {
            if (*sample_band == band_) {
                pending_band_.reset();
            } else {
                if (!pending_band_ || pending_band_->value != *sample_band) {
                    pending_band_ = PendingBand{*sample_band, now};
                }
                const auto held_ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(now - pending_band_->since).count();
                if (held_ms >= config_.debounce_ms) {
                    result.previous_band = band_;
                    band_ = *sample_band;
                    result.current_band = band_;
                    result.band_changed = true;
                    pending_band_.reset();
                }
            }
        } else {
            pending_band_.reset();
        }

        if (const auto sample_state = classify_state(raw_pwm_us)) {
            if (*sample_state == state_) {
                pending_state_.reset();
            } else {
                if (!pending_state_ || pending_state_->value != *sample_state) {
                    pending_state_ = PendingState{*sample_state, now};
                }
                const auto held_ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(now - pending_state_->since).count();
                if (held_ms >= config_.debounce_ms) {
                    result.previous = state_;
                    state_ = *sample_state;
                    result.current = state_;
                    result.state_changed = true;
                    pending_state_.reset();
                    if (result.previous == RcSwitchState::Active && state_ == RcSwitchState::Inactive) {
                        result.triggered = true;
                    }
                }
            }
        } else {
            pending_state_.reset();
        }

        if (!had_any_baseline && (result.state_changed || result.band_changed)) {
            result.baseline_established = true;
        }
        return result;
    }

    void reset_link() { reset_all(); }

    void reset_signal() { reset_all(); }

    RcSwitchState state() const { return state_; }

    RcThreePosBand band() const { return band_; }

    const RcSmoothTakeoverConfig& config() const { return config_; }

   private:
    struct PendingState {
        RcSwitchState value;
        Clock::time_point since;
    };

    struct PendingBand {
        RcThreePosBand value;
        Clock::time_point since;
    };

    std::optional<RcSwitchState> classify_state(std::uint16_t pwm_us) const {
        if (pwm_us >= static_cast<std::uint16_t>(config_.high_us)) {
            return RcSwitchState::Active;
        }
        if (pwm_us <= static_cast<std::uint16_t>(config_.low_us)) {
            return RcSwitchState::Inactive;
        }
        return std::nullopt;
    }

    static std::optional<RcThreePosBand> classify_band(std::uint16_t pwm_us) {
        if (pwm_us <= kLowBandMaxUs) {
            return RcThreePosBand::Low;
        }
        if (pwm_us >= kHighBandMinUs) {
            return RcThreePosBand::High;
        }
        if (pwm_us >= kMidBandMinUs && pwm_us <= kMidBandMaxUs) {
            return RcThreePosBand::Mid;
        }
        return std::nullopt;
    }

    void clear_pending() {
        pending_state_.reset();
        pending_band_.reset();
    }

    void reset_all() {
        state_ = RcSwitchState::Unknown;
        band_ = RcThreePosBand::Unknown;
        clear_pending();
    }

    static constexpr std::uint16_t kMinValidPwmUs = 800;
    static constexpr std::uint16_t kMaxValidPwmUs = 2200;
    static constexpr std::uint16_t kLowBandMaxUs = 1300;
    static constexpr std::uint16_t kMidBandMinUs = 1350;
    static constexpr std::uint16_t kMidBandMaxUs = 1650;
    static constexpr std::uint16_t kHighBandMinUs = 1700;

    RcSmoothTakeoverConfig config_;
    RcSwitchState state_ = RcSwitchState::Unknown;
    RcThreePosBand band_ = RcThreePosBand::Unknown;
    std::optional<PendingState> pending_state_;
    std::optional<PendingBand> pending_band_;
};

}  // namespace plane::flight_control
