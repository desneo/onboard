#pragma once

#include <array>

#include "model/message.h"

namespace plane::geo {

/// 统一地理计算工具（ARCHITECTURE §21/ADR-012）；GeographicLib 类型不出本模块。
class GeoCalculator {
   public:
    /// 两点间大地线距离（米）。
    static double distance_m(const plane::common::GeoPoint& from, const plane::common::GeoPoint& to);

    /// from 到 to 的方位角（度，北 0，顺时针，0–360）。
    static double bearing_deg(const plane::common::GeoPoint& from, const plane::common::GeoPoint& to);

    /// 以 origin (latitude, longitude, altitude) 为局部参考原点，将 point 转换为 NED 坐标 [N, E, D]（米）。
    static std::array<double, 3> wgs84_to_ned_m(const plane::common::GeoPoint& origin,
                                                const plane::common::GeoPoint& point);
};

}  // namespace plane::geo
