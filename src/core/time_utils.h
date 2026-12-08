#pragma once

#include <cstdint>
#include <ctime>

namespace plane::core {

/// 单调时钟当前时间（毫秒，steady_clock）；供各模块统一取时间基准。
std::int64_t now_ms();

/// CLOCK_MONOTONIC 当前时间（秒），与 e2e_alg 内部黑匣子同源。
inline double mono_now_s() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1.0e-9;
}

}  // namespace plane::core
