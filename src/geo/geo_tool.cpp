#include "geo/geo_tool.h"

#include <GeographicLib/Constants.hpp>
#include <GeographicLib/Geodesic.hpp>
#include <GeographicLib/LocalCartesian.hpp>

namespace plane::geo {
namespace {

const GeographicLib::Geodesic& geodesic() {
    static const GeographicLib::Geodesic instance(GeographicLib::Constants::WGS84_a(),
                                                  GeographicLib::Constants::WGS84_f());
    return instance;
}

}  // namespace

double GeoCalculator::distance_m(const plane::common::GeoPoint& from, const plane::common::GeoPoint& to) {
    double distance = 0.0;
    double azimuth = 0.0;
    double reverse_azimuth = 0.0;
    geodesic().Inverse(from.latitude, from.longitude, to.latitude, to.longitude, distance, azimuth, reverse_azimuth);
    return distance;
}

double GeoCalculator::bearing_deg(const plane::common::GeoPoint& from, const plane::common::GeoPoint& to) {
    double distance = 0.0;
    double azimuth = 0.0;
    double reverse_azimuth = 0.0;
    geodesic().Inverse(from.latitude, from.longitude, to.latitude, to.longitude, distance, azimuth, reverse_azimuth);
    double bearing = azimuth;
    if (bearing < 0.0) {
        bearing += 360.0;
    }
    return bearing;
}

std::array<double, 3> GeoCalculator::wgs84_to_ned_m(const plane::common::GeoPoint& origin,
                                                    const plane::common::GeoPoint& point) {
    GeographicLib::LocalCartesian projection(origin.latitude, origin.longitude, static_cast<double>(origin.altitude));
    double east_m = 0.0;
    double north_m = 0.0;
    double up_m = 0.0;
    projection.Forward(point.latitude, point.longitude, static_cast<double>(point.altitude), east_m, north_m, up_m);
    return {north_m, east_m, -up_m};
}

}  // namespace plane::geo
