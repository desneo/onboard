#pragma once

#include <cmath>

namespace plane::core {

/// 日志按固定小数位显示时，将舍入后为零的值规范为正零，避免输出 -0.00。
inline double normalize_log_zero(double value, unsigned decimal_places) {
    double half_unit = 0.5;
    for (unsigned index = 0; index < decimal_places; ++index) {
        half_unit /= 10.0;
    }
    return std::abs(value) < half_unit ? 0.0 : value;
}

}  // namespace plane::core
